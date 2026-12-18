//! Integration tests verifying that real `cf-codesign` physics & geometry
//! targets plug cleanly into the published `DesignOptimizer` ask–tell seam
//! (`sim_autograd::codesign` / `cortenforge::sim::codesign`).

use std::sync::Arc;

use cf_codesign::{
    AdamDesignOptimizer, CandidateEvaluation, CoDesignProblem, DesignOptimizer, EvaluatedPoint,
    FdGradientDescent, LatticeTarget, OptError, ProblemSpec, RouteTarget, RunConfig, StopReason,
    optimize_with, optimize_with_batch_evaluator,
};
use cf_design::Solid;
use nalgebra::{Point3, Vector3, vector};
use sim_truss::{Load, Strut, Support, Truss2};

fn obstacle_route_target() -> RouteTarget {
    RouteTarget::new(
        Arc::new(Solid::capsule(1.0, 3.0)),
        Point3::new(-3.0, 0.0, 0.0),
        Point3::new(3.0, 0.0, 0.0),
        2,
        0.3,
        0.1,
        10.0,
        40,
    )
}

fn off_axis_start(target: &RouteTarget) -> Vec<f64> {
    let mut x = target.straight_line();
    // Perturb off the degenerate symmetry axis so gradients break symmetry.
    x[1] += 0.2;
    x[4] += 0.2;
    x
}

#[test]
fn route_target_optimizes_through_pluggable_adam_and_fd_gd() {
    let target = obstacle_route_target();
    let x0 = off_axis_start(&target);
    let loss0 = target.objective(&x0);

    // 1. Built-in gradient-based AdamDesignOptimizer.
    let mut adam = AdamDesignOptimizer::with_lr(0.05).expect("valid lr");
    let cfg = RunConfig::default().with_max_iters(150).with_loss_tol(1e-6);
    let res_adam = optimize_with(&target, &x0, &mut adam, &cfg).expect("adam optimize_with");
    assert!(
        res_adam.loss < loss0 * 0.5,
        "expected AdamDesignOptimizer to substantially lower route loss ({} vs start {})",
        res_adam.loss,
        loss0
    );
    assert!(res_adam.loss.is_finite());

    // 2. Built-in derivative-free batched FdGradientDescent (uses try_evaluate_loss).
    let mut fd = FdGradientDescent::with_lr_and_step(0.05, 1e-4).expect("valid fd config");
    let res_fd = optimize_with(&target, &x0, &mut fd, &cfg).expect("fd optimize_with");
    assert!(
        res_fd.loss < loss0 * 0.5,
        "expected FdGradientDescent to substantially lower route loss ({} vs start {})",
        res_fd.loss,
        loss0
    );
    assert!(res_fd.loss.is_finite());
    assert!(res_fd.final_grad_inf.is_nan());
}

#[test]
fn route_target_accepts_custom_external_batch_optimizer() {
    /// Custom external-style derivative-free coordinate pattern-search batch optimizer.
    struct CoordinatePatternSearch {
        radius: f64,
        min_radius: f64,
        center: Vec<f64>,
        best_loss: f64,
        n_params: usize,
        done: bool,
    }

    impl DesignOptimizer for CoordinatePatternSearch {
        fn name(&self) -> &'static str {
            "custom-pattern"
        }

        fn needs_gradient(&self) -> bool {
            false
        }

        fn init(&mut self, spec: &ProblemSpec) -> Result<(), OptError> {
            self.n_params = spec.n_params;
            self.center = spec.initial_params.clone();
            self.best_loss = f64::INFINITY;
            self.done = false;
            Ok(())
        }

        fn ask(&mut self) -> Vec<Vec<f64>> {
            if self.done || self.radius < self.min_radius {
                return Vec::new();
            }
            let mut batch = vec![self.center.clone()];
            for i in 0..self.n_params {
                let mut plus = self.center.clone();
                plus[i] += self.radius;
                batch.push(plus);
                let mut minus = self.center.clone();
                minus[i] -= self.radius;
                batch.push(minus);
            }
            batch
        }

        fn tell(&mut self, evaluations: &[CandidateEvaluation]) -> Result<(), OptError> {
            let mut improved = false;
            for eval in evaluations {
                if let Ok(ref pt) = eval.outcome
                    && pt.loss < self.best_loss
                {
                    self.best_loss = pt.loss;
                    self.center = eval.params.clone();
                    improved = true;
                }
            }
            if !improved {
                self.radius *= 0.5;
                if self.radius < self.min_radius {
                    self.done = true;
                }
            }
            Ok(())
        }
    }

    let target = obstacle_route_target();
    let x0 = off_axis_start(&target);
    let loss0 = target.objective(&x0);
    let spec = ProblemSpec::from_problem(&target, &x0).expect("valid ProblemSpec");

    let mut pattern = CoordinatePatternSearch {
        radius: 0.4,
        min_radius: 1e-2,
        center: Vec::new(),
        best_loss: f64::INFINITY,
        n_params: 0,
        done: false,
    };

    let cfg = RunConfig::default().with_max_iters(120).with_loss_tol(0.0);
    let mut batches_seen = 0usize;
    let res = optimize_with_batch_evaluator(&spec, &mut pattern, &cfg, |batch, needs_grad| {
        assert!(!needs_grad);
        batches_seen += 1;
        batch
            .iter()
            .map(|p| {
                CandidateEvaluation::new(
                    p.clone(),
                    target.try_evaluate_loss(p).map(EvaluatedPoint::loss_only),
                )
            })
            .collect()
    })
    .expect("custom batch optimizer succeeds");

    assert!(batches_seen > 0);
    assert!(
        matches!(
            res.stop_reason,
            StopReason::OptimizerStopped | StopReason::MaxIters
        ),
        "unexpected stop reason: {:?}",
        res.stop_reason
    );
    assert!(
        res.loss < loss0 * 0.5,
        "expected custom pattern optimizer to lower route loss ({} vs start {})",
        res.loss,
        loss0
    );
    // Verify the returned route clears the obstacle cylinder/capsule noticeably better than x0.
    let mid = Vector3::new(res.params[0], res.params[1], res.params[2]);
    assert!(
        mid.y.abs() > 0.5,
        "expected route to clear obstacle, mid={mid:?}"
    );
}

#[test]
fn lattice_target_try_evaluate_and_loss_both_fail_closed_on_overflow() {
    // Simple 2-bar determinate 2D truss with huge volume penalty weight: at p = [345, 345],
    // physical areas are ~6.7e149 (finite), truss compliance succeeds, and penalty_weight * volume
    // overflows to +inf — both try_evaluate and try_evaluate_loss must fail closed.
    let truss = Truss2::new(
        vec![vector![0.0, 0.0], vector![0.0, 1.0], vector![1.0, 0.5]],
        vec![
            Strut {
                i: 0,
                j: 2,
                youngs_modulus: 1.0,
            },
            Strut {
                i: 1,
                j: 2,
                youngs_modulus: 1.0,
            },
        ],
        vec![
            Support {
                node: 0,
                fixed: [true, true],
            },
            Support {
                node: 1,
                fixed: [true, true],
            },
        ],
        vec![Load {
            node: 2,
            force: vector![0.0, -1.0],
        }],
    )
    .expect("valid 2-bar truss");
    let target = LatticeTarget::new(truss, 1.0e200);
    assert!(target.try_evaluate_loss(&[345.0, 345.0]).is_err());
    assert!(target.try_evaluate(&[345.0, 345.0]).is_err());
}
