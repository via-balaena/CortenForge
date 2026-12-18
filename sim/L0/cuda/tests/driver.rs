//! The driver module on a device (`docs/SOFT_CUDA_EXECUTOR_PLAN.md`, M4):
//! the device and its context, modules and the JIT's error log, memory, launches,
//! graphs, events and threads.
//!
//! Each test skips on a machine without NVIDIA's driver or a device, unless
//! the run sets `CF_REQUIRE_CUDA` (`sim_cuda::test_support`).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    unsafe_code
)]

use std::time::Instant;

use sim_cuda::test_support::context_or_skip;
use sim_cuda::{Arg, Context, Device, Error, Function, Grid, Module, Stream, driver_version};
use sim_wgsl_gen::Source;
use sim_wgsl_gen::ptx::{HEADER, Options, Param, Shared, kernel};

/// Two kernels by hand, in the shape `sim-wgsl-gen` emits: a thread an item,
/// returning past the count.
/// - `axpy`: `out[i] = a * x[i] + y[i]`, rounded twice, as Rust's `f32` does.
/// - `increment`: `x[i] += 1`.
const PTX: &str = "
.version 7.8
.target sm_89
.address_size 64

.visible .entry axpy(
	.param .u64 axpy_x,
	.param .u64 axpy_y,
	.param .u64 axpy_out,
	.param .f32 axpy_a,
	.param .u32 axpy_n
)
{
	.reg .pred %p<2>;
	.reg .b32 %r<6>;
	.reg .f32 %f<5>;
	.reg .b64 %rd<11>;

	mov.u32 %r1, %ctaid.x;
	mov.u32 %r2, %ntid.x;
	mov.u32 %r3, %tid.x;
	mad.lo.u32 %r4, %r1, %r2, %r3;
	ld.param.u32 %r5, [axpy_n];
	setp.ge.u32 %p1, %r4, %r5;
	@%p1 bra DONE;
	ld.param.u64 %rd1, [axpy_x];
	ld.param.u64 %rd2, [axpy_y];
	ld.param.u64 %rd3, [axpy_out];
	cvta.to.global.u64 %rd4, %rd1;
	cvta.to.global.u64 %rd5, %rd2;
	cvta.to.global.u64 %rd6, %rd3;
	mul.wide.u32 %rd7, %r4, 4;
	add.s64 %rd8, %rd4, %rd7;
	add.s64 %rd9, %rd5, %rd7;
	add.s64 %rd10, %rd6, %rd7;
	ld.global.f32 %f1, [%rd8];
	ld.global.f32 %f2, [%rd9];
	ld.param.f32 %f3, [axpy_a];
	mul.rn.f32 %f4, %f3, %f1;
	add.rn.f32 %f4, %f4, %f2;
	st.global.f32 [%rd10], %f4;
DONE:
	ret;
}

.visible .entry increment(
	.param .u64 increment_x,
	.param .u32 increment_n
)
{
	.reg .pred %p<2>;
	.reg .b32 %r<8>;
	.reg .b64 %rd<5>;

	mov.u32 %r1, %ctaid.x;
	mov.u32 %r2, %ntid.x;
	mov.u32 %r3, %tid.x;
	mad.lo.u32 %r4, %r1, %r2, %r3;
	ld.param.u32 %r5, [increment_n];
	setp.ge.u32 %p1, %r4, %r5;
	@%p1 bra DONE;
	ld.param.u64 %rd1, [increment_x];
	cvta.to.global.u64 %rd2, %rd1;
	mul.wide.u32 %rd3, %r4, 4;
	add.s64 %rd4, %rd2, %rd3;
	ld.global.u32 %r6, [%rd4];
	add.u32 %r7, %r6, 1;
	st.global.u32 [%rd4], %r7;
DONE:
	ret;
}

.visible .entry spin(
	.param .u64 spin_x,
	.param .u32 spin_iters
)
{
	.reg .pred %p<2>;
	.reg .b32 %r<3>;
	.reg .b64 %rd<3>;

	ld.param.u64 %rd1, [spin_x];
	cvta.to.global.u64 %rd2, %rd1;
	ld.param.u32 %r1, [spin_iters];
	mov.u32 %r2, 0;
LOOP:
	add.u32 %r2, %r2, 1;
	st.volatile.global.u32 [%rd2], %r2;
	setp.lt.u32 %p1, %r2, %r1;
	@%p1 bra LOOP;
	ret;
}
";

/// `spin`'s iterations: a single thread counting into `x[0]`, one volatile
/// store a step, for a tenth of a second or so on the 4070 Ti.
const SPIN: u32 = 30_000_000;

/// A value no kernel here writes, to fill memory a kernel must leave alone.
const SENTINEL: u32 = 0x5EED;

/// `u32`s in the buffer whose free a drop inside a capture puts off: 2^29
/// bytes, so that the change in free memory stands clear of what the tests
/// running beside it allocate and free.
const BIG: usize = 128 << 20;

/// The free-memory reading's tolerance for those other tests.
const SLACK: usize = 64 << 20;

/// Threads a block, as the executor will launch them.
const BLOCK: u32 = 64;

fn module(context: &Context) -> Module {
    context.load_module(PTX).unwrap_or_else(|e| panic!("{e}"))
}

/// A deterministic stream of `u32`s (a 32-bit LCG's high bits, mixed).
fn numbers(seed: u32) -> impl FnMut() -> u32 {
    let mut state = u64::from(seed).wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
    move || {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (state >> 32) as u32
    }
}

/// Finite `f32`s of every magnitude, subnormals among them.
fn finite_floats(seed: u32, count: usize) -> Vec<f32> {
    let mut next = numbers(seed);
    let mut out = Vec::with_capacity(count);
    while out.len() < count {
        let x = f32::from_bits(next());
        if x.is_finite() {
            out.push(x);
        }
    }
    out
}

/// The same bits, or both `NaN`: an invalid operation gives a `NaN` whose
/// bits differ by design (the default `NaN` of x86 is negative, the GPU's
/// positive).
const fn same(a: f32, b: f32) -> bool {
    a.to_bits() == b.to_bits() || (a.is_nan() && b.is_nan())
}

#[test]
fn the_driver_and_the_device_describe_themselves() {
    let Some(context) = context_or_skip("device") else {
        return;
    };
    let version = driver_version().unwrap();
    assert!(
        version
            >= sim_cuda::Version {
                major: 12,
                minor: 4
            },
        "{version}"
    );
    let count = Device::count().unwrap();
    assert!(count >= 1);
    let device = context.device();
    assert_eq!(device.ordinal(), 0);
    assert_eq!(Device::get(0).unwrap(), device);
    let name = device.name().unwrap();
    let (major, minor) = device.compute_capability().unwrap();
    let multiprocessors = device.multiprocessors().unwrap();
    let memory = device.total_memory().unwrap();
    eprintln!(
        "  CUDA {version}, {count} device(s); 0: {name}, sm_{major}{minor}, {multiprocessors} SMs, {:.1} GiB",
        memory as f64 / f64::from(1u32 << 30)
    );
    assert!(!name.is_empty());
    assert!(major >= 5, "compute capability {major}.{minor}");
    assert!(multiprocessors > 0);
    assert!(memory > 0);
    assert_eq!(
        Device::get(count).unwrap_err(),
        Error::NoDevice {
            ordinal: count,
            count
        }
    );
}

#[test]
fn buffers_hold_what_was_written_bit_for_bit() {
    let Some(context) = context_or_skip("buffers") else {
        return;
    };
    let stream = context.stream().unwrap();

    // Every bit pattern survives, NaN payloads and negative zero among them.
    let mut next = numbers(1);
    let bits: Vec<u32> = (0..10_000)
        .map(|_| next())
        .chain([0x8000_0000, 0x7FC0_1234, 0xFF80_0001])
        .collect();
    let floats: Vec<f32> = bits.iter().map(|&b| f32::from_bits(b)).collect();
    let buffer = stream.upload(&floats).unwrap();
    assert_eq!(buffer.len(), floats.len());
    let back: Vec<u32> = stream
        .read(&buffer)
        .unwrap()
        .iter()
        .map(|x| x.to_bits())
        .collect();
    assert_eq!(back, bits);

    // An element of several words keeps its stride.
    let triples: Vec<[f32; 3]> = (0..1000u16)
        .map(|i| [f32::from(i), -f32::from(i), 0.5])
        .collect();
    let buffer = stream.upload(&triples).unwrap();
    assert_eq!(stream.read(&buffer).unwrap(), triples);

    // Zeros; a write; a copy; a zeroing.
    let mut a = stream.zeros::<u32>(4096).unwrap();
    assert!(stream.read(&a).unwrap().iter().all(|&x| x == 0));
    let data: Vec<u32> = (0..4096).collect();
    stream.write(&mut a, &data).unwrap();
    let mut b = stream.zeros::<u32>(4096).unwrap();
    stream.copy(&a, &mut b).unwrap();
    assert_eq!(stream.read(&b).unwrap(), data);
    stream.zero(&mut a).unwrap();
    assert!(stream.read(&a).unwrap().iter().all(|&x| x == 0));
    let mut out = vec![7u32; 4096];
    stream.read_into(&b, &mut out).unwrap();
    assert_eq!(out, data);

    // Lengths must match.
    assert_eq!(
        stream.write(&mut a, &data[..10]).unwrap_err(),
        Error::Length { from: 10, to: 4096 }
    );
    assert_eq!(
        stream.read_into(&a, &mut out[..5]).unwrap_err(),
        Error::Length { from: 4096, to: 5 }
    );
    let mut short = stream.zeros::<u32>(3).unwrap();
    assert_eq!(
        stream.copy(&a, &mut short).unwrap_err(),
        Error::Length { from: 4096, to: 3 }
    );

    // An empty buffer is a buffer.
    let empty = stream.upload::<f32>(&[]).unwrap();
    assert!(empty.is_empty());
    assert!(stream.read(&empty).unwrap().is_empty());
    assert!(stream.zeros::<u32>(0).unwrap().is_empty());
}

#[test]
fn the_jit_reports_its_work_and_its_refusals() {
    let Some(context) = context_or_skip("jit") else {
        return;
    };
    let module = module(&context);
    let axpy = module.function("axpy").unwrap();
    assert_eq!(axpy.name(), "axpy");
    assert_eq!(axpy.parameter_sizes(), [8, 8, 8, 4, 4]);
    assert_eq!(
        module.function("increment").unwrap().parameter_sizes(),
        [8, 4]
    );
    let registers = axpy.registers().unwrap();
    assert!((1..=255).contains(&registers), "{registers}");
    assert_eq!(axpy.local_bytes().unwrap(), 0);
    assert!(axpy.max_threads_per_block().unwrap() >= BLOCK);

    match module.function("no_such_kernel").unwrap_err() {
        Error::Driver { call, name, .. } => {
            assert_eq!(call, "cuModuleGetFunction");
            assert_eq!(name, "CUDA_ERROR_NOT_FOUND");
        }
        other => panic!("{other:?}"),
    }
    assert_eq!(
        module.function("a\0b").unwrap_err(),
        Error::Nul("a kernel's name")
    );

    // An instruction with an operand missing.
    let broken = PTX.replace("add.u32 %r7, %r6, 1;", "add.u32 %r7, %r6;");
    match context.load_module(&broken).unwrap_err() {
        Error::Jit { name, log, .. } => {
            eprintln!("  JIT error log:\n{log}");
            assert_eq!(name, "CUDA_ERROR_INVALID_PTX");
            assert!(!log.is_empty());
        }
        other => panic!("{other:?}"),
    }
    assert_eq!(
        context.load_module("\0").unwrap_err(),
        Error::Nul("the PTX")
    );
}

#[test]
fn a_launch_computes_what_the_cpu_does_and_only_its_items() {
    let Some(context) = context_or_skip("launch") else {
        return;
    };
    let stream = context.stream().unwrap();
    let axpy = module(&context).function("axpy").unwrap();
    // Not a multiple of the block, so the last block has threads past the
    // count, which must write nothing.
    let n = 100_003usize;
    let (x, y) = (finite_floats(2, n), finite_floats(3, n));
    let a = 1.000_123_4f32;
    let (dx, dy) = (stream.upload(&x).unwrap(), stream.upload(&y).unwrap());
    let sentinel = f32::from_bits(0x7FC0_BEEF);
    let out = stream
        .upload(&vec![sentinel; n + 2 * BLOCK as usize])
        .unwrap();
    let count = u32::try_from(n).unwrap();
    // SAFETY: axpy reads x[i] and y[i] and writes out[i] for i below the
    // count, and every buffer holds at least that many.
    unsafe {
        stream
            .launch(
                &axpy,
                Grid::items(count, BLOCK),
                &[dx.arg(), dy.arg(), out.arg(), a.into(), count.into()],
            )
            .unwrap();
    }
    let got = stream.read(&out).unwrap();
    let differ = (0..n).filter(|&i| !same(got[i], a * x[i] + y[i])).count();
    assert_eq!(differ, 0, "{differ} of {n} differ from the CPU");
    assert!(got[n..].iter().all(|v| v.to_bits() == sentinel.to_bits()));
}

#[test]
fn a_launch_whose_arguments_do_not_fit_is_refused_before_the_driver() {
    let Some(context) = context_or_skip("refusals") else {
        return;
    };
    let stream = context.stream().unwrap();
    let axpy = module(&context).function("axpy").unwrap();
    let x = stream.zeros::<f32>(4).unwrap();
    let grid = Grid::items(4, BLOCK);
    let four = [x.arg(), x.arg(), x.arg(), 1.0f32.into()];
    assert_eq!(
        refusal(&stream, &axpy, grid, &four),
        "4 arguments for 5 parameters"
    );
    let scalar_for_pointer = [x.arg(), 2.0f32.into(), x.arg(), 1.0f32.into(), 4u32.into()];
    assert_eq!(
        refusal(&stream, &axpy, grid, &scalar_for_pointer),
        "parameter 1 takes 8 bytes, and was given an f32 of 4"
    );
    let fitting = [x.arg(), x.arg(), x.arg(), 1.0f32.into(), 4u32.into()];
    assert!(refusal(&stream, &axpy, Grid::items(4, 0), &fitting).starts_with("an empty grid"));
}

/// The message of the refusal of launching `function` with `args`.
fn refusal(stream: &Stream, function: &Function, grid: Grid, args: &[Arg<'_>]) -> String {
    // SAFETY: the launch is refused before it reaches the driver.
    match unsafe { stream.launch(function, grid, args) } {
        Err(Error::Launch { function, message }) => {
            assert_eq!(
                function, "axpy",
                "refusal error must report axpy kernel name"
            );
            message
        }
        other => panic!("{other:?}"),
    }
}

/// The count and the grid for `increment` over `n` counters.
fn increments(n: usize) -> (u32, Grid) {
    let count = u32::try_from(n).unwrap();
    (count, Grid::items(count, BLOCK))
}

#[test]
fn a_graph_replays_its_launches_and_runs_nothing_while_captured() {
    let Some(context) = context_or_skip("graph") else {
        return;
    };
    let mut stream = context.stream().unwrap();
    let increment = module(&context).function("increment").unwrap();
    let n = 10_000;
    let (count, grid) = increments(n);
    let counters = stream.zeros::<u32>(n).unwrap();

    let mut capture = stream.capture().unwrap();
    for _ in 0..10 {
        // SAFETY: increment reads and writes x[i] for i below the count,
        // which is the buffer's length.
        unsafe { capture.launch(&increment, grid, &[counters.arg(), count.into()]) }.unwrap();
    }
    let graph = capture.finish().unwrap();
    assert!(
        stream.read(&counters).unwrap().iter().all(|&c| c == 0),
        "a capture records, it does not run"
    );

    stream.upload_graph(&graph).unwrap();
    for _ in 0..5 {
        stream.launch_graph(&graph).unwrap();
    }
    assert!(stream.read(&counters).unwrap().iter().all(|&c| c == 50));
}

#[test]
fn a_graph_keeps_the_buffers_it_uses_alive() {
    let Some(context) = context_or_skip("graph lifetimes") else {
        return;
    };
    let mut stream = context.stream().unwrap();
    let increment = module(&context).function("increment").unwrap();
    let n = 4096;
    let (count, grid) = increments(n);
    let mut scratch = stream.zeros::<u32>(n).unwrap();
    let mut out = stream.zeros::<u32>(n).unwrap();

    // Each replay: zero the scratch, count to three in it, copy it out.
    let mut capture = stream.capture().unwrap();
    capture.zero(&mut scratch).unwrap();
    for _ in 0..3 {
        // SAFETY: as in the test above; the scratch holds `count` counters.
        unsafe { capture.launch(&increment, grid, &[scratch.arg(), count.into()]) }.unwrap();
    }
    capture.copy(&scratch, &mut out).unwrap();
    let graph = capture.finish().unwrap();
    // The graph's handle on the scratch is now the only one.
    drop(scratch);
    // Memory of the scratch's size, made now. Had the drop freed the scratch,
    // this would most likely take its address (the driver reuses a freed
    // address for the next allocation of its size), and each replay would
    // zero and count in it. A freed address stays mapped, so without this
    // decoy a graph writing into freed memory would go unseen: in review,
    // this test passed with the graph holding nothing at all.
    let decoy = stream.upload(&vec![SENTINEL; n]).unwrap();

    for _ in 0..4 {
        stream.launch_graph(&graph).unwrap();
    }
    assert!(stream.read(&out).unwrap().iter().all(|&c| c == 3));
    assert!(
        stream.read(&decoy).unwrap().iter().all(|&d| d == SENTINEL),
        "the graph wrote into memory allocated after its scratch was dropped"
    );
    drop(graph);
    // The scratch, freed with the graph, leaves the stream sound.
    // SAFETY: as in the test above; `out` holds `count` counters.
    unsafe { stream.launch(&increment, grid, &[out.arg(), count.into()]) }.unwrap();
    assert!(stream.read(&out).unwrap().iter().all(|&c| c == 4));
}

#[test]
fn a_capture_is_undisturbed_by_other_threads_work() {
    let Some(context) = context_or_skip("capture beside threads") else {
        return;
    };
    let mut stream = context.stream().unwrap();
    let increment = module(&context).function("increment").unwrap();
    let n = 1000;
    let (count, grid) = increments(n);
    let counters = stream.zeros::<u32>(n).unwrap();
    let (opened, worked) = (std::sync::Barrier::new(2), std::sync::Barrier::new(2));
    let graph = std::thread::scope(|scope| {
        let capturing = scope.spawn(|| {
            let mut capture = stream.capture().unwrap();
            opened.wait();
            worked.wait();
            // SAFETY: as in the tests above.
            unsafe { capture.launch(&increment, grid, &[counters.arg(), count.into()]) }.unwrap();
            capture.finish().unwrap()
        });
        scope.spawn(|| {
            opened.wait();
            // While the capture is open: allocate, copy both ways, free; load
            // and unload a module; launch, and drop a graph of its own.
            let mut other = context.stream().unwrap();
            let buffer = other.upload(&[1u32, 2, 3]).unwrap();
            assert_eq!(other.read(&buffer).unwrap(), [1, 2, 3]);
            drop(buffer);
            let module = module(&context);
            let increment = module.function("increment").unwrap();
            let mine = other.zeros::<u32>(4).unwrap();
            let mut capture = other.capture().unwrap();
            // SAFETY: as in the tests above; `mine` holds 4 counters.
            unsafe {
                capture.launch(
                    &increment,
                    Grid::items(4, BLOCK),
                    &[mine.arg(), 4u32.into()],
                )
            }
            .unwrap();
            let graph = capture.finish().unwrap();
            other.launch_graph(&graph).unwrap();
            assert_eq!(other.read(&mine).unwrap(), [1; 4]);
            drop((graph, increment, module));
            worked.wait();
        });
        capturing.join().unwrap()
    });
    stream.launch_graph(&graph).unwrap();
    assert!(stream.read(&counters).unwrap().iter().all(|&c| c == 1));
}

#[test]
fn an_abandoned_capture_leaves_the_stream_as_it_was() {
    let Some(context) = context_or_skip("abandoned capture") else {
        return;
    };
    let mut stream = context.stream().unwrap();
    let increment = module(&context).function("increment").unwrap();
    let n = 1000;
    let (count, grid) = increments(n);
    let counters = stream.zeros::<u32>(n).unwrap();
    {
        let mut capture = stream.capture().unwrap();
        // SAFETY: as in the tests above.
        unsafe { capture.launch(&increment, grid, &[counters.arg(), count.into()]) }.unwrap();
    }
    // SAFETY: as in the tests above.
    unsafe { stream.launch(&increment, grid, &[counters.arg(), count.into()]) }.unwrap();
    assert!(stream.read(&counters).unwrap().iter().all(|&c| c == 1));
}

#[test]
fn events_time_the_work_between_them() {
    let Some(context) = context_or_skip("events") else {
        return;
    };
    let stream = context.stream().unwrap();
    let increment = module(&context).function("increment").unwrap();
    let n = 1 << 20;
    let (count, grid) = increments(n);
    let counters = stream.zeros::<u32>(n).unwrap();
    let (start, end) = (context.event().unwrap(), context.event().unwrap());
    stream.record(&start).unwrap();
    for _ in 0..20 {
        // SAFETY: as in the tests above.
        unsafe { stream.launch(&increment, grid, &[counters.arg(), count.into()]) }.unwrap();
    }
    stream.record(&end).unwrap();
    let seconds = start.seconds_to(&end).unwrap();
    eprintln!("  20 launches over 2^20 items: {:.1} µs", seconds * 1e6);
    assert!(seconds > 0.0 && seconds < 10.0, "{seconds}");
    assert!(stream.read(&counters).unwrap().iter().all(|&c| c == 20));
}

#[test]
fn one_context_serves_every_thread() {
    let Some(context) = context_or_skip("threads") else {
        return;
    };
    let shared: Stream = context.stream().unwrap();
    let increment = module(&context).function("increment").unwrap();
    let n = 2048;
    let (count, grid) = increments(n);
    let counters = shared.zeros::<u32>(n).unwrap();
    std::thread::scope(|scope| {
        for t in 0..4u32 {
            let (context, increment) = (context.clone(), increment.clone());
            scope.spawn(move || {
                // Each thread with its own stream and buffer.
                let stream = context.stream().unwrap();
                let data: Vec<u32> = (0..n as u32).map(|i| i * 4 + t).collect();
                let buffer = stream.upload(&data).unwrap();
                // SAFETY: as in the tests above.
                unsafe { stream.launch(&increment, grid, &[buffer.arg(), count.into()]) }.unwrap();
                let back = stream.read(&buffer).unwrap();
                assert!(back.iter().zip(&data).all(|(b, d)| *b == d + 1));
            });
        }
    });
    // A stream and a buffer made on this thread, used from another.
    std::thread::scope(|scope| {
        scope.spawn(|| {
            // SAFETY: as in the tests above.
            unsafe { shared.launch(&increment, grid, &[counters.arg(), count.into()]) }.unwrap();
        });
    });
    assert!(shared.read(&counters).unwrap().iter().all(|&c| c == 1));
}

/// Launch `spin` on one thread, counting into `x[0]`.
fn spin(stream: &Stream, function: &Function, x: &sim_cuda::DeviceBuffer<u32>) {
    // SAFETY: spin writes x[0] only, and every buffer here holds at least one.
    unsafe { stream.launch(function, Grid::items(1, 1), &[x.arg(), SPIN.into()]) }.unwrap();
}

/// The drops free and unload without synchronizing first, on the strength of
/// the driver's free and unload waiting for the work still using what they
/// release (plan, M4 status). This holds the driver to it.
#[test]
fn freeing_and_unloading_wait_for_the_kernels_still_using_them() {
    let Some(context) = context_or_skip("free and unload wait") else {
        return;
    };
    let (busy, other) = (context.stream().unwrap(), context.stream().unwrap());
    let spinner = module(&context).function("spin").unwrap();

    // How long `spin` runs, on the GPU's clock.
    let probe = busy.zeros::<u32>(1).unwrap();
    let (start, end) = (context.event().unwrap(), context.event().unwrap());
    busy.record(&start).unwrap();
    spin(&busy, &spinner, &probe);
    busy.record(&end).unwrap();
    let runs = start.seconds_to(&end).unwrap();
    assert_eq!(busy.read(&probe).unwrap(), [SPIN]);

    // A free under a kernel still writing the memory. A free that waits
    // takes as long as the kernel has left to run, all of it but the
    // microseconds since the launch.
    let x = busy.zeros::<u32>(1024).unwrap();
    let address = format!("{:?}", x.arg());
    spin(&busy, &spinner, &x);
    let started = Instant::now();
    drop(x);
    let waited = started.elapsed().as_secs_f64();
    assert!(
        waited >= 0.5 * runs,
        "the free returned after {:.1} ms, under a kernel that runs {:.1} ms",
        waited * 1e3,
        runs * 1e3
    );
    // And memory of its size made now, usually at its address, is left alone.
    let sentinel = vec![SENTINEL; 1024];
    let y = other.upload(&sentinel).unwrap();
    busy.synchronize().unwrap();
    assert_eq!(other.read(&y).unwrap(), sentinel);
    eprintln!(
        "  spin runs {:.1} ms; a free under it waited {:.1} ms; the next allocation {} its address",
        runs * 1e3,
        waited * 1e3,
        if format!("{:?}", y.arg()) == address {
            "took"
        } else {
            "did not take"
        }
    );

    // An unload under a kernel still running the module's code: a kernel
    // whose code went from under it would fault, and the wait would say so.
    let spare = context.load_module(PTX).unwrap();
    let spare_spin = spare.function("spin").unwrap();
    let z = busy.zeros::<u32>(1).unwrap();
    spin(&busy, &spare_spin, &z);
    let started = Instant::now();
    drop((spare_spin, spare));
    let waited = started.elapsed().as_secs_f64();
    busy.synchronize().unwrap();
    assert_eq!(busy.read(&z).unwrap(), [SPIN]);
    assert!(
        waited >= 0.5 * runs,
        "the unload returned after {:.1} ms, under a kernel that runs {:.1} ms",
        waited * 1e3,
        runs * 1e3
    );
}

/// What a test expects refused on a thread with a capture open: the refusal's
/// operation.
fn refused<T: std::fmt::Debug>(result: Result<T, Error>) -> &'static str {
    match result {
        Err(Error::CaptureOpen { operation }) => operation,
        other => panic!("expected a refusal, got {other:?}"),
    }
}

/// On a thread with a capture open the driver forbids allocating, freeing,
/// waiting, copying to or from the host and loading a module, and each
/// breaks the capture; a module load does while appearing to succeed. They
/// are refused before the driver sees them, and the capture survives.
#[test]
fn a_thread_with_a_capture_open_is_refused_what_would_break_it() {
    let Some(context) = context_or_skip("capture's own thread") else {
        return;
    };
    let mut stream = context.stream().unwrap();
    let other = context.stream().unwrap();
    let increment = module(&context).function("increment").unwrap();
    let n = 256;
    let (count, grid) = increments(n);
    let counters = stream.zeros::<u32>(n).unwrap();
    let mut target = other.zeros::<u32>(n).unwrap();
    let event = context.event().unwrap();
    other.record(&event).unwrap();

    let mut capture = stream.capture().unwrap();
    assert_eq!(refused(other.upload(&[1u32])), "allocating device memory");
    assert_eq!(refused(other.zeros::<u32>(4)), "allocating device memory");
    assert_eq!(
        refused(other.write(&mut target, &vec![1; n])),
        "writing to the device"
    );
    assert_eq!(refused(other.read(&target)), "reading from the device");
    assert_eq!(refused(other.synchronize()), "waiting for a stream");
    assert_eq!(refused(event.synchronize()), "waiting for an event");
    assert_eq!(refused(context.load_module(PTX)), "loading a module");
    assert_eq!(refused(context.free_memory()), "reading the free memory");
    // SAFETY: as in the tests above.
    unsafe { capture.launch(&increment, grid, &[counters.arg(), count.into()]) }.unwrap();
    let graph = capture.finish().unwrap();
    stream.launch_graph(&graph).unwrap();
    assert!(stream.read(&counters).unwrap().iter().all(|&c| c == 1));
    // Once the capture has ended, the thread may do all of it again.
    other.write(&mut target, &vec![7; n]).unwrap();
    assert!(other.read(&target).unwrap().iter().all(|&t| t == 7));
}

/// A drop on a thread with a capture open is put off, not attempted: the
/// driver would refuse the free, lose the memory for good and break the
/// capture (demonstrated in review). The memory is freed when the capture
/// ends.
#[test]
fn a_drop_inside_a_capture_is_put_off_and_then_freed() {
    let Some(context) = context_or_skip("drop inside a capture") else {
        return;
    };
    let mut stream = context.stream().unwrap();
    let increment = module(&context).function("increment").unwrap();
    let n = 256;
    let (count, grid) = increments(n);
    let counters = stream.zeros::<u32>(n).unwrap();
    let before = context.free_memory().unwrap();
    let big = stream.zeros::<u32>(BIG).unwrap();
    let with_big = context.free_memory().unwrap();
    assert!(
        before - with_big > 4 * BIG - SLACK,
        "the allocation did not show"
    );

    let mut capture = stream.capture().unwrap();
    drop(big);
    // SAFETY: as in the tests above.
    unsafe { capture.launch(&increment, grid, &[counters.arg(), count.into()]) }.unwrap();
    let graph = capture.finish().unwrap();
    let after = context.free_memory().unwrap();
    assert!(
        after > with_big + 4 * BIG - SLACK,
        "the memory dropped inside the capture was never freed: {} MiB free with it, {} MiB after",
        with_big >> 20,
        after >> 20
    );
    stream.launch_graph(&graph).unwrap();
    assert!(stream.read(&counters).unwrap().iter().all(|&c| c == 1));
}

/// A recording this crate refuses never reaches the driver, so the driver
/// would end the capture without it and make a graph missing that work. The
/// capture makes no graph instead.
#[test]
fn a_refused_recording_fails_the_capture() {
    let Some(context) = context_or_skip("refused recording") else {
        return;
    };
    let mut stream = context.stream().unwrap();
    let increment = module(&context).function("increment").unwrap();
    let n = 64;
    let (count, grid) = increments(n);
    let counters = stream.zeros::<u32>(n).unwrap();
    let mut short = stream.zeros::<u32>(n / 2).unwrap();

    let mut capture = stream.capture().unwrap();
    // SAFETY: refused before the driver sees it (one argument of two).
    let refusal = unsafe { capture.launch(&increment, grid, &[counters.arg()]) }.unwrap_err();
    assert!(matches!(refusal, Error::Launch { .. }), "{refusal:?}");
    // SAFETY: as in the tests above.
    unsafe { capture.launch(&increment, grid, &[counters.arg(), count.into()]) }.unwrap();
    match capture.finish().unwrap_err() {
        Error::CaptureFailed { first } => assert_eq!(*first, refusal),
        other => panic!("{other:?}"),
    }

    let mut capture = stream.capture().unwrap();
    let mismatch = capture.copy(&counters, &mut short).unwrap_err();
    assert_eq!(mismatch, Error::Length { from: n, to: n / 2 });
    match capture.finish().unwrap_err() {
        Error::CaptureFailed { first } => assert_eq!(*first, mismatch),
        other => panic!("{other:?}"),
    }
    // Neither capture ran anything, and the stream is free for more.
    assert!(stream.read(&counters).unwrap().iter().all(|&c| c == 0));
}

/// The kernel `tests/kernels/gather.rs`, compiled here at `f32`.
mod cpu {
    #![allow(dead_code, missing_docs)]
    type R = f32;
    include!("kernels/gather.rs");
}

#[test]
fn a_generated_kernel_runs_as_its_rust_does() {
    let Some(context) = context_or_skip("generated kernel") else {
        return;
    };
    let stream = context.stream().unwrap();
    let shared = Shared::with_kernels(
        &[],
        &[Source {
            path: "sim/L0/cuda/tests/kernels/gather.rs",
            text: include_str!("kernels/gather.rs"),
        }],
    )
    .unwrap_or_else(|e| panic!("{e}"));

    // Random incidence lists over 50 000 nodes, of 0 to 11 entries.
    let nodes = 50_000usize;
    let mut next = numbers(4);
    let mut offsets = vec![0u32];
    let mut entries = Vec::new();
    for _ in 0..nodes {
        for _ in 0..next() % 12 {
            entries.push(next() % 20_000);
        }
        offsets.push(u32::try_from(entries.len()).unwrap());
    }
    let values: Vec<f32> = (0..20_000)
        .map(|_| (next() % 2_000_001) as f32 * 1e-3 - 1000.0)
        .collect();
    let scale = 0.731_f32;
    let expected: Vec<f32> = (0..nodes as u32)
        .map(|a| cpu::gather(a, &offsets, &entries, &values, scale))
        .collect();

    let (d_offsets, d_entries, d_values) = (
        stream.upload(&offsets).unwrap(),
        stream.upload(&entries).unwrap(),
        stream.upload(&values).unwrap(),
    );
    let count = u32::try_from(nodes).unwrap();
    for options in [
        Options::default(),
        Options {
            value_numbering: true,
            maxnreg: Some(40),
        },
    ] {
        let k = kernel(&shared, "gather", options).unwrap_or_else(|e| panic!("{e}"));
        let module = context
            .load_module(&format!("{HEADER}{}", k.text))
            .unwrap_or_else(|e| panic!("{e}"));
        let function = module.function("gather").unwrap();
        // The generator's parameter list is the launch's, in order and size.
        let sizes: Vec<usize> = k
            .params
            .iter()
            .map(|p| match p {
                Param::Pointer(_) => 8,
                Param::F32(_) | Param::U32(_) | Param::S32(_) | Param::Count => 4,
            })
            .collect();
        assert_eq!(function.parameter_sizes(), sizes);
        assert_eq!(k.output_words, 1);
        let out = stream.zeros::<f32>(nodes).unwrap();
        // SAFETY: gather reads offsets[a] and offsets[a + 1] for a below the
        // count (offsets has count + 1), entries at the slots between them,
        // values at the entries (each below 20 000), and writes out[a].
        unsafe {
            stream
                .launch(
                    &function,
                    Grid::items(count, BLOCK),
                    &[
                        d_offsets.arg(),
                        d_entries.arg(),
                        d_values.arg(),
                        scale.into(),
                        out.arg(),
                        count.into(),
                    ],
                )
                .unwrap();
        }
        let got = stream.read(&out).unwrap();
        let differ = got
            .iter()
            .zip(&expected)
            .filter(|(g, e)| g.to_bits() != e.to_bits())
            .count();
        assert_eq!(
            differ, 0,
            "{options:?}: {differ} of {nodes} differ from the CPU"
        );
        eprintln!(
            "  gather {options:?}: {} registers, {} bytes spilled; 0 of {nodes} differ",
            function.registers().unwrap(),
            function.local_bytes().unwrap()
        );
    }
}
