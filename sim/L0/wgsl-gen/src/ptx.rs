//! The PTX backend: the shared math inlined into kernels for NVIDIA's driver
//! JIT, `.version 7.8`, `.target sm_89` (`docs/SOFT_GPU_PTX_SPIKE_PLAN.md`).
//!
//! - **Every call is inlined.** Inlining a call to a function already being
//!   inlined is refused: recursion has no end. Each `let` becomes fresh
//!   virtual registers. The source is already in single-assignment form,
//!   since nothing is mutated. Arrays (indexed only by literals) and structs
//!   are flattened to one register a scalar.
//! - **Every f32 add, sub and mul carries `.rn`**, which keeps the JIT from
//!   contracting a multiply and an add into an FMA, as Rust never does. `/` is
//!   `div.rn.f32` and `sqrt` is `sqrt.rn.f32`, both correctly rounded.
//!   Nothing is `.ftz`.
//! - **`min`, `max` and `clamp` follow the CPU's choices.** For `min` and
//!   `max` that is the `NaN` rule Rust documents: the operand that is not
//!   `NaN`. For `+0` against `−0`, which Rust leaves unspecified, it is what
//!   rustc's x86-64 code does: the second operand. An ARM CPU's `fminnm`
//!   orders `−0` below `+0` instead. `clamp` is Rust's definition, two
//!   comparisons and selects, so a `NaN` stays a `NaN`.
//! - **Integers are Rust's.**
//!   - An unsuffixed integer literal is an `i32`, Rust's fallback, until an
//!     operand, a declared type, a parameter or a return type makes it a
//!     `u32`.
//!   - A shift amount is masked to its low five bits, as in a Rust release
//!     build and in WGSL; PTX itself clamps it at 32.
//! - So the kernels compute the CPU's f32 bit for bit on an x86-64 CPU (spike
//!   §10d, `docs/SOFT_CUDA_EXECUTOR_PLAN.md` §5 M2).
//! - **Value numbering** ([`Options::value_numbering`]) emits an identical pure
//!   instruction once. It changes no result, only the registers a kernel
//!   needs.
//!
//! Kernels are built with [`Entry`]: its parameters and item index, loads and
//! stores in an array-of-structs layout, and calls into the shared math.

use std::collections::HashMap;

use crate::ir::{self, BinaryOp, IntSuffix, Kind, TyName, UnaryOp};
use crate::{Error, Source};

/// A module's header: PTX ISA 7.8 is the first with `sm_89` (spike §10b, B2).
pub const HEADER: &str = ".version 7.8\n.target sm_89\n.address_size 64\n";

/// How a kernel is emitted.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Options {
    /// Emit each identical pure instruction once.
    pub value_numbering: bool,
    /// The registers a thread may use (`.maxnreg`), or the JIT's choice.
    pub maxnreg: Option<u32>,
}

/// A value in registers: a scalar operand (a register or an immediate), or an
/// aggregate of them.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Value {
    /// An `R`, as `f32`.
    F(String),
    /// A `u32`.
    U(String),
    /// An `i32`.
    I(String),
    /// A `bool`, as a predicate.
    B(String),
    /// An array's elements.
    Array(Vec<Self>),
    /// A struct's name and fields, in declared order.
    Struct(String, Vec<(String, Self)>),
}

impl Value {
    /// The scalar leaves: arrays in index order, structs in field order.
    #[must_use]
    pub fn leaves(&self) -> Vec<Self> {
        match self {
            Self::Array(items) => items.iter().flat_map(Self::leaves).collect(),
            Self::Struct(_, fields) => fields.iter().flat_map(|(_, v)| v.leaves()).collect(),
            scalar => vec![scalar.clone()],
        }
    }
}

/// The shared math, checked and lowered once, that kernels call into.
pub struct Shared {
    functions: HashMap<String, ir::Function>,
    structs: HashMap<String, Vec<(String, TyName)>>,
    constants: HashMap<String, ir::Const>,
}

impl Shared {
    /// Check `sources` against the subset and keep their items.
    ///
    /// # Errors
    /// [`Error::Refused`] if a source leaves the subset.
    pub fn new(sources: &[Source<'_>]) -> Result<Self, Error> {
        let module = crate::front::lower(sources)?;
        let mut shared = Self {
            functions: HashMap::new(),
            structs: HashMap::new(),
            constants: HashMap::new(),
        };
        for item in module.units.into_iter().flat_map(|unit| unit.items) {
            match item {
                ir::Item::Function(f) => {
                    shared.functions.insert(f.name.clone(), f);
                }
                ir::Item::Struct(s) => {
                    let fields = s.fields.into_iter().map(|f| (f.name, f.ty)).collect();
                    shared.structs.insert(s.name, fields);
                }
                ir::Item::Const(c) => {
                    shared.constants.insert(c.name.clone(), c);
                }
            }
        }
        Ok(shared)
    }

    /// A struct's field names, in declared order.
    #[must_use]
    pub fn fields(&self, name: &str) -> Option<Vec<&str>> {
        self.structs
            .get(name)
            .map(|fields| fields.iter().map(|(n, _)| n.as_str()).collect())
    }
}

fn unsupported(message: impl Into<String>) -> Error {
    Error::Ptx {
        message: message.into(),
    }
}

/// Whether an operand is an immediate rather than a register.
fn immediate(operand: &str) -> bool {
    !operand.starts_with('%')
}

type Env = HashMap<String, Value>;

/// A kernel's instructions under construction, and its register counts.
struct Body<'a> {
    shared: &'a Shared,
    options: Options,
    code: String,
    counts: [usize; 4],
    /// Value numbering: an instruction and its operands, to the register it set.
    numbered: HashMap<String, String>,
    /// The functions being inlined, outermost first.
    active: Vec<String>,
    inlined: usize,
}

/// A register class: its counter and its name's prefix.
#[derive(Clone, Copy)]
enum Class {
    Pred,
    B32,
    F32,
    B64,
}

impl Class {
    const fn index(self) -> usize {
        self as usize
    }
    const fn prefix(self) -> &'static str {
        match self {
            Self::Pred => "%p",
            Self::B32 => "%r",
            Self::F32 => "%f",
            Self::B64 => "%rd",
        }
    }
}

impl Body<'_> {
    fn fresh(&mut self, class: Class) -> String {
        self.counts[class.index()] += 1;
        format!("{}{}", class.prefix(), self.counts[class.index()])
    }

    fn op(&mut self, line: &str) {
        self.code.push('\t');
        self.code.push_str(line);
        self.code.push_str(";\n");
    }

    /// `instr d, operands` into a fresh `d` of `class`, or the register an
    /// identical instruction already set.
    fn pure(&mut self, instr: &str, operands: &str, class: Class) -> String {
        let key = format!("{instr} {operands}");
        if self.options.value_numbering
            && let Some(d) = self.numbered.get(&key)
        {
            return d.clone();
        }
        let d = self.fresh(class);
        self.op(&format!("{instr} {d}, {operands}"));
        if self.options.value_numbering {
            self.numbered.insert(key, d.clone());
        }
        d
    }

    fn declarations(&self) -> String {
        let [p, r, f, d] = self.counts;
        format!(
            "\t.reg .pred %p<{}>;\n\t.reg .b32 %r<{}>;\n\t.reg .f32 %f<{}>;\n\t.reg .b64 %rd<{}>;\n",
            p + 1,
            r + 1,
            f + 1,
            d + 1
        )
    }

    /// A register holding the f32 `v`, moving an immediate into one.
    fn f32_register(&mut self, v: &str) -> String {
        if immediate(v) {
            let r = self.fresh(Class::F32);
            self.op(&format!("mov.f32 {r}, {v}"));
            r
        } else {
            v.to_string()
        }
    }

    /// A register holding the 32-bit integer `v`, moving an immediate into one.
    fn b32_register(&mut self, v: &str) -> String {
        if immediate(v) {
            let r = self.fresh(Class::B32);
            self.op(&format!("mov.b32 {r}, {v}"));
            r
        } else {
            v.to_string()
        }
    }

    fn call(&mut self, name: &str, args: Vec<Value>) -> Result<Value, Error> {
        let shared = self.shared;
        let f = shared
            .functions
            .get(name)
            .ok_or_else(|| unsupported(format!("no shared function `{name}`")))?;
        if self.active.iter().any(|active| active == name) {
            return Err(unsupported(format!(
                "`{name}` calls itself, through {}: recursion cannot be inlined",
                self.active.join(" → ")
            )));
        }
        if f.params.len() != args.len() {
            return Err(unsupported(format!(
                "`{name}` takes {} arguments, given {}",
                f.params.len(),
                args.len()
            )));
        }
        self.inlined += 1;
        self.active.push(name.to_string());
        let mut env = Env::new();
        for ((param, ty), arg) in f.params.iter().zip(args) {
            let arg = self.retype(arg, ty);
            env.insert(param.clone(), arg);
        }
        let result = (|| {
            for binding in &f.body.lets {
                let mut v = self.expr(&binding.value.expr, &env)?;
                if let Some(ty) = &binding.annotation {
                    v = self.retype(v, ty);
                }
                env.insert(binding.name.clone(), v);
            }
            let v = self.expr(&f.body.value.expr, &env)?;
            Ok(self.retype(v, &f.returns))
        })();
        self.active.pop();
        result
    }

    /// An integer value takes the signedness its declared type gives it (the
    /// bits are the same), through arrays and structs.
    fn retype(&self, v: Value, ty: &TyName) -> Value {
        match (v, ty) {
            (Value::U(s), TyName::I32) => Value::I(s),
            (Value::I(s), TyName::U32) => Value::U(s),
            (Value::Array(items), TyName::Array(element, _)) => Value::Array(
                items
                    .into_iter()
                    .map(|item| self.retype(item, element))
                    .collect(),
            ),
            (Value::Struct(name, fields), TyName::Struct(_)) => {
                let declared = self.shared.structs.get(&name).cloned().unwrap_or_default();
                Value::Struct(
                    name,
                    fields
                        .into_iter()
                        .map(|(field, v)| {
                            let v = match declared.iter().find(|(f, _)| *f == field) {
                                Some((_, ty)) => self.retype(v, ty),
                                None => v,
                            };
                            (field, v)
                        })
                        .collect(),
                )
            }
            (v, _) => v,
        }
    }

    /// A literal's value: an immediate, or a predicate set to it.
    fn literal(&mut self, kind: &Kind) -> Result<Value, Error> {
        Ok(match kind {
            Kind::Float(digits) => {
                // rustc rounds a float literal to `R` correctly; so does `parse`.
                let v: f32 = digits
                    .parse()
                    .map_err(|_| unsupported(format!("float literal {digits}")))?;
                Value::F(format!("0f{:08X}", v.to_bits()))
            }
            Kind::Int(digits, IntSuffix::U32) => Value::U(digits.clone()),
            // Unsuffixed, an `i32` until something makes it a `u32`.
            Kind::Int(digits, _) => Value::I(digits.clone()),
            Kind::Bool(b) => {
                let r = self.fresh(Class::B32);
                self.op(&format!("mov.b32 {r}, {}", u32::from(*b)));
                Value::B(self.pure("setp.ne.u32", &format!("{r}, 0"), Class::Pred))
            }
            _ => return Err(unsupported("not a literal")),
        })
    }

    fn expr(&mut self, e: &ir::Expr, env: &Env) -> Result<Value, Error> {
        Ok(match &e.kind {
            literal @ (Kind::Float(_) | Kind::Int(..) | Kind::Bool(_)) => self.literal(literal)?,
            Kind::Name(name) => {
                if let Some(v) = env.get(name) {
                    v.clone()
                } else if let Some(c) = self.shared.constants.get(name) {
                    let v = self.expr(&c.value, &Env::new())?;
                    self.retype(v, &c.ty)
                } else {
                    return Err(unsupported(format!("unbound name `{name}`")));
                }
            }
            Kind::Paren(inner) => self.expr(inner, env)?,
            Kind::Binary(op, left, right) => {
                let l = self.expr(left, env)?;
                let r = self.expr(right, env)?;
                self.binary(*op, l, r)?
            }
            Kind::Unary(op, inner) => {
                let v = self.expr(inner, env)?;
                self.unary(*op, v)?
            }
            Kind::Call(name, args) => {
                let args = args
                    .iter()
                    .map(|a| self.expr(a, env))
                    .collect::<Result<Vec<_>, _>>()?;
                self.call(name, args)?
            }
            Kind::Method(method, receiver, args) => {
                let receiver = self.expr(receiver, env)?;
                let args = args
                    .iter()
                    .map(|a| self.expr(a, env))
                    .collect::<Result<Vec<_>, _>>()?;
                self.method(method, receiver, args)?
            }
            Kind::Field(base, member) => match self.expr(base, env)? {
                Value::Struct(_, fields) => fields
                    .into_iter()
                    .find(|(name, _)| name == member)
                    .map(|(_, v)| v)
                    .ok_or_else(|| unsupported(format!("no field `{member}`")))?,
                other => return Err(unsupported(format!("field of {other:?}"))),
            },
            Kind::Index(base, position) => {
                let position: usize = position
                    .parse()
                    .map_err(|_| unsupported(format!("index {position}")))?;
                match self.expr(base, env)? {
                    Value::Array(mut items) if position < items.len() => items.swap_remove(position),
                    other => return Err(unsupported(format!("index {position} of {other:?}"))),
                }
            }
            Kind::Array(items) => Value::Array(
                items
                    .iter()
                    .map(|x| self.expr(x, env))
                    .collect::<Result<_, _>>()?,
            ),
            Kind::Struct(name, values) => {
                let fields = self
                    .shared
                    .structs
                    .get(name)
                    .ok_or_else(|| unsupported(format!("no struct `{name}`")))?
                    .clone();
                let mut out = Vec::new();
                for ((field, ty), value) in fields.iter().zip(values) {
                    let v = self.expr(value, env)?;
                    out.push((field.clone(), self.retype(v, ty)));
                }
                Value::Struct(name.clone(), out)
            }
            Kind::If(condition, then, otherwise) => {
                let Value::B(p) = self.expr(condition, env)? else {
                    return Err(unsupported("an `if` on a value that is not a bool"));
                };
                let a = self.expr(then, env)?;
                let b = self.expr(otherwise, env)?;
                self.select(&p, a, b)?
            }
            Kind::Cast(target, inner) => {
                let v = self.expr(inner, env)?;
                self.cast(v, target)?
            }
        })
    }

    /// Two integer operands made one signedness: an unsuffixed literal, an
    /// `i32` immediate, takes a `u32` operand's.
    fn unify(left: Value, right: Value) -> (Value, Value) {
        match (left, right) {
            (Value::U(a), Value::I(b)) if immediate(&b) => (Value::U(a), Value::U(b)),
            (Value::I(a), Value::U(b)) if immediate(&a) => (Value::U(a), Value::U(b)),
            pair => pair,
        }
    }

    /// `left << amount` or `left >> amount` on an integer: the amount masked
    /// to its low five bits, as Rust's release build and WGSL take it.
    fn shift(&mut self, op: BinaryOp, left: &Value, amount: &Value) -> Result<Value, Error> {
        let (Value::U(a) | Value::I(a), Value::U(s) | Value::I(s)) = (left, amount) else {
            return Err(unsupported(format!("a shift of {left:?} by {amount:?}")));
        };
        let masked = if immediate(s) {
            let value: i64 = s
                .parse()
                .map_err(|_| unsupported(format!("shift amount {s}")))?;
            (value & 31).to_string()
        } else {
            self.pure("and.b32", &format!("{s}, 31"), Class::B32)
        };
        let a = self.b32_register(a);
        let signed = matches!(left, Value::I(_));
        let instr = match (op, signed) {
            (BinaryOp::Shl, _) => "shl.b32",
            (_, false) => "shr.u32",
            (_, true) => "shr.s32",
        };
        let d = self.pure(instr, &format!("{a}, {masked}"), Class::B32);
        Ok(if signed { Value::I(d) } else { Value::U(d) })
    }

    fn binary(&mut self, op: BinaryOp, left: Value, right: Value) -> Result<Value, Error> {
        if matches!(op, BinaryOp::Shl | BinaryOp::Shr) {
            return self.shift(op, &left, &right);
        }
        let (left, right) = Self::unify(left, right);
        let (instr, class, kind) = match (&left, &right) {
            (Value::F(_), Value::F(_)) => match op {
                BinaryOp::Add => ("add.rn.f32", Class::F32, 'f'),
                BinaryOp::Sub => ("sub.rn.f32", Class::F32, 'f'),
                BinaryOp::Mul => ("mul.rn.f32", Class::F32, 'f'),
                BinaryOp::Div => ("div.rn.f32", Class::F32, 'f'),
                BinaryOp::Lt => ("setp.lt.f32", Class::Pred, 'b'),
                BinaryOp::Le => ("setp.le.f32", Class::Pred, 'b'),
                BinaryOp::Gt => ("setp.gt.f32", Class::Pred, 'b'),
                BinaryOp::Ge => ("setp.ge.f32", Class::Pred, 'b'),
                BinaryOp::Eq => ("setp.eq.f32", Class::Pred, 'b'),
                // Rust's `!=` is true when either side is NaN: unordered.
                BinaryOp::Ne => ("setp.neu.f32", Class::Pred, 'b'),
                _ => return Err(unsupported(format!("`{}` on R", op.symbol()))),
            },
            (Value::U(_), Value::U(_)) => match op {
                BinaryOp::Add => ("add.u32", Class::B32, 'u'),
                BinaryOp::Sub => ("sub.u32", Class::B32, 'u'),
                BinaryOp::Mul => ("mul.lo.u32", Class::B32, 'u'),
                BinaryOp::Div => ("div.u32", Class::B32, 'u'),
                BinaryOp::Rem => ("rem.u32", Class::B32, 'u'),
                BinaryOp::BitAnd => ("and.b32", Class::B32, 'u'),
                BinaryOp::BitOr => ("or.b32", Class::B32, 'u'),
                BinaryOp::BitXor => ("xor.b32", Class::B32, 'u'),
                BinaryOp::Lt => ("setp.lo.u32", Class::Pred, 'b'),
                BinaryOp::Le => ("setp.ls.u32", Class::Pred, 'b'),
                BinaryOp::Gt => ("setp.hi.u32", Class::Pred, 'b'),
                BinaryOp::Ge => ("setp.hs.u32", Class::Pred, 'b'),
                BinaryOp::Eq => ("setp.eq.u32", Class::Pred, 'b'),
                BinaryOp::Ne => ("setp.ne.u32", Class::Pred, 'b'),
                _ => return Err(unsupported(format!("`{}` on u32", op.symbol()))),
            },
            (Value::I(_), Value::I(_)) => match op {
                BinaryOp::Add => ("add.s32", Class::B32, 'i'),
                BinaryOp::Sub => ("sub.s32", Class::B32, 'i'),
                BinaryOp::Mul => ("mul.lo.s32", Class::B32, 'i'),
                BinaryOp::Div => ("div.s32", Class::B32, 'i'),
                BinaryOp::Rem => ("rem.s32", Class::B32, 'i'),
                BinaryOp::BitAnd => ("and.b32", Class::B32, 'i'),
                BinaryOp::BitOr => ("or.b32", Class::B32, 'i'),
                BinaryOp::BitXor => ("xor.b32", Class::B32, 'i'),
                BinaryOp::Lt => ("setp.lt.s32", Class::Pred, 'b'),
                BinaryOp::Le => ("setp.le.s32", Class::Pred, 'b'),
                BinaryOp::Gt => ("setp.gt.s32", Class::Pred, 'b'),
                BinaryOp::Ge => ("setp.ge.s32", Class::Pred, 'b'),
                BinaryOp::Eq => ("setp.eq.s32", Class::Pred, 'b'),
                BinaryOp::Ne => ("setp.ne.s32", Class::Pred, 'b'),
                _ => return Err(unsupported(format!("`{}` on i32", op.symbol()))),
            },
            (Value::B(_), Value::B(_)) => match op {
                BinaryOp::And | BinaryOp::BitAnd => ("and.pred", Class::Pred, 'b'),
                BinaryOp::Or | BinaryOp::BitOr => ("or.pred", Class::Pred, 'b'),
                BinaryOp::Ne | BinaryOp::BitXor => ("xor.pred", Class::Pred, 'b'),
                BinaryOp::Eq => {
                    let operands = format!("{}, {}", scalar(&left), scalar(&right));
                    let differ = self.pure("xor.pred", &operands, Class::Pred);
                    return Ok(Value::B(self.pure("not.pred", &differ, Class::Pred)));
                }
                _ => return Err(unsupported(format!("`{}` on bool", op.symbol()))),
            },
            _ => {
                return Err(unsupported(format!(
                    "operands {left:?} {} {right:?}",
                    op.symbol()
                )));
            }
        };
        // Two immediates (a constant met by a literal): the first in a register.
        let first = scalar(&left).to_string();
        let first = if immediate(&first) && immediate(scalar(&right)) {
            match left {
                Value::F(_) => self.f32_register(&first),
                _ => self.b32_register(&first),
            }
        } else {
            first
        };
        let d = self.pure(instr, &format!("{first}, {}", scalar(&right)), class);
        Ok(match kind {
            'f' => Value::F(d),
            'u' => Value::U(d),
            'i' => Value::I(d),
            _ => Value::B(d),
        })
    }

    fn unary(&mut self, op: UnaryOp, v: Value) -> Result<Value, Error> {
        Ok(match (op, v) {
            (UnaryOp::Neg, Value::F(a)) => {
                let a = self.f32_register(&a);
                Value::F(self.pure("neg.f32", &a, Class::F32))
            }
            // A literal's sign is folded: `-(-5)` is `5`.
            (UnaryOp::Neg, Value::I(a)) if immediate(&a) => Value::I(
                a.strip_prefix('-')
                    .map_or_else(|| format!("-{a}"), ToString::to_string),
            ),
            (UnaryOp::Neg, Value::I(a)) => Value::I(self.pure("neg.s32", &a, Class::B32)),
            (UnaryOp::Not, Value::B(a)) => Value::B(self.pure("not.pred", &a, Class::Pred)),
            (UnaryOp::Not, Value::U(a)) => {
                let a = self.b32_register(&a);
                Value::U(self.pure("not.b32", &a, Class::B32))
            }
            (UnaryOp::Not, Value::I(a)) => {
                let a = self.b32_register(&a);
                Value::I(self.pure("not.b32", &a, Class::B32))
            }
            (op, v) => return Err(unsupported(format!("`{}` on {v:?}", op.symbol()))),
        })
    }

    /// `min` or `max` on f32s, as rustc's x86-64 code computes it: `x` where it
    /// is strictly on the side asked for, else `y` unless `y` is `NaN`.
    fn min_max(&mut self, max: bool, x: &str, y: &str) -> String {
        let (x, y) = (self.f32_register(x), self.f32_register(y));
        let compare = if max { "setp.gt.f32" } else { "setp.lt.f32" };
        let strictly = self.pure(compare, &format!("{x}, {y}"), Class::Pred);
        let y_nan = self.pure("setp.nan.f32", &format!("{y}, {y}"), Class::Pred);
        let take_x = self.pure("or.pred", &format!("{strictly}, {y_nan}"), Class::Pred);
        self.pure("selp.f32", &format!("{x}, {y}, {take_x}"), Class::F32)
    }

    fn method(&mut self, name: &str, receiver: Value, args: Vec<Value>) -> Result<Value, Error> {
        match receiver {
            Value::F(x) => self.float_method(name, &x, &args),
            Value::U(_) | Value::I(_) => self.integer_method(name, &receiver, args),
            other => Err(unsupported(format!("`.{name}()` on {other:?}"))),
        }
    }

    fn float_method(&mut self, name: &str, x: &str, args: &[Value]) -> Result<Value, Error> {
        Ok(Value::F(match (name, args) {
            ("abs" | "sqrt" | "floor", []) => {
                let instr = match name {
                    "abs" => "abs.f32",
                    "sqrt" => "sqrt.rn.f32",
                    _ => "cvt.rmi.f32.f32",
                };
                let x = self.f32_register(x);
                self.pure(instr, &x, Class::F32)
            }
            ("min", [Value::F(y)]) => self.min_max(false, x, y),
            ("max", [Value::F(y)]) => self.min_max(true, x, y),
            // Rust: `if self < min { min }`, then `if self > max { max }`.
            ("clamp", [Value::F(lo), Value::F(hi)]) => {
                let x = self.f32_register(x);
                let below = self.pure("setp.lt.f32", &format!("{x}, {lo}"), Class::Pred);
                let raised = self.pure("selp.f32", &format!("{lo}, {x}, {below}"), Class::F32);
                let above = self.pure("setp.gt.f32", &format!("{raised}, {hi}"), Class::Pred);
                self.pure("selp.f32", &format!("{hi}, {raised}, {above}"), Class::F32)
            }
            _ => return Err(unsupported(format!("`.{name}()` on R with {args:?}"))),
        }))
    }

    fn integer_method(&mut self, name: &str, receiver: &Value, args: Vec<Value>) -> Result<Value, Error> {
        let signed = matches!(receiver, Value::I(_));
        // Each argument takes the receiver's signedness, as a literal would.
        let args: Vec<String> = args
            .into_iter()
            .map(|a| match (Self::unify(receiver.clone(), a), signed) {
                ((_, Value::U(s)), false) | ((_, Value::I(s)), true) => Ok(s),
                ((_, other), _) => Err(unsupported(format!("`.{name}()` given {other:?}"))),
            })
            .collect::<Result<_, _>>()?;
        let (Value::U(x) | Value::I(x)) = receiver else {
            unreachable!("an integer receiver")
        };
        let x = self.b32_register(x);
        let ty = if signed { "s32" } else { "u32" };
        let d = match (name, args.as_slice()) {
            ("min" | "max", [y]) => self.pure(&format!("{name}.{ty}"), &format!("{x}, {y}"), Class::B32),
            // Rust's `Ord::clamp`: `max(lo)`, then `min(hi)`, for integers.
            ("clamp", [lo, hi]) => {
                let raised = self.pure(&format!("max.{ty}"), &format!("{x}, {lo}"), Class::B32);
                self.pure(&format!("min.{ty}"), &format!("{raised}, {hi}"), Class::B32)
            }
            ("abs", []) if signed => self.pure("abs.s32", &x, Class::B32),
            _ => return Err(unsupported(format!("`.{name}()` on {ty}"))),
        };
        Ok(if signed { Value::I(d) } else { Value::U(d) })
    }

    /// `if condition { then } else { otherwise }`, both already evaluated.
    fn select(&mut self, condition: &str, then: Value, otherwise: Value) -> Result<Value, Error> {
        let c = condition;
        let (then, otherwise) = Self::unify(then, otherwise);
        Ok(match (then, otherwise) {
            (Value::F(x), Value::F(y)) => {
                Value::F(self.pure("selp.f32", &format!("{x}, {y}, {c}"), Class::F32))
            }
            (Value::U(x), Value::U(y)) => {
                Value::U(self.pure("selp.b32", &format!("{x}, {y}, {c}"), Class::B32))
            }
            (Value::I(x), Value::I(y)) => {
                Value::I(self.pure("selp.b32", &format!("{x}, {y}, {c}"), Class::B32))
            }
            (Value::B(x), Value::B(y)) => {
                let taken = self.pure("and.pred", &format!("{c}, {x}"), Class::Pred);
                let not = self.pure("not.pred", c, Class::Pred);
                let left = self.pure("and.pred", &format!("{not}, {y}"), Class::Pred);
                Value::B(self.pure("or.pred", &format!("{taken}, {left}"), Class::Pred))
            }
            (Value::Array(xs), Value::Array(ys)) if xs.len() == ys.len() => Value::Array(
                xs.into_iter()
                    .zip(ys)
                    .map(|(x, y)| self.select(c, x, y))
                    .collect::<Result<_, _>>()?,
            ),
            (Value::Struct(name, xs), Value::Struct(_, ys)) => Value::Struct(
                name,
                xs.into_iter()
                    .zip(ys)
                    .map(|((field, x), (_, y))| Ok((field, self.select(c, x, y)?)))
                    .collect::<Result<_, Error>>()?,
            ),
            (then, otherwise) => {
                return Err(unsupported(format!(
                    "select over {then:?} and {otherwise:?}"
                )));
            }
        })
    }

    fn cast(&mut self, v: Value, to: &TyName) -> Result<Value, Error> {
        Ok(match (v, to) {
            (Value::F(x), TyName::Real) => Value::F(x),
            (Value::U(x), TyName::Real) => {
                let x = self.b32_register(&x);
                Value::F(self.pure("cvt.rn.f32.u32", &x, Class::F32))
            }
            (Value::I(x), TyName::Real) => {
                let x = self.b32_register(&x);
                Value::F(self.pure("cvt.rn.f32.s32", &x, Class::F32))
            }
            // Rust's `as` from a float saturates and takes NaN to 0, as `cvt.rzi` does.
            (Value::F(x), TyName::U32) => {
                let x = self.f32_register(&x);
                Value::U(self.pure("cvt.rzi.u32.f32", &x, Class::B32))
            }
            (Value::F(x), TyName::I32) => {
                let x = self.f32_register(&x);
                Value::I(self.pure("cvt.rzi.s32.f32", &x, Class::B32))
            }
            (Value::U(x) | Value::I(x), TyName::U32) => Value::U(x),
            (Value::U(x) | Value::I(x), TyName::I32) => Value::I(x),
            (v, t) => return Err(unsupported(format!("cast of {v:?} to {t:?}"))),
        })
    }

    /// A value of type `ty` from the next scalars of `leaves`, each checked
    /// against the scalar type it fills.
    fn build(&self, ty: &TyName, leaves: &mut std::vec::IntoIter<Value>) -> Result<Value, Error> {
        let mut next = |want: &str| {
            leaves
                .next()
                .ok_or_else(|| unsupported(format!("too few scalars: a {want} is missing")))
        };
        Ok(match ty {
            TyName::Real => match next("R")? {
                f @ Value::F(_) => f,
                other => return Err(unsupported(format!("an R field given {other:?}"))),
            },
            TyName::U32 => match next("u32")? {
                u @ Value::U(_) => u,
                other => return Err(unsupported(format!("a u32 field given {other:?}"))),
            },
            TyName::I32 => match next("i32")? {
                i @ Value::I(_) => i,
                other => return Err(unsupported(format!("an i32 field given {other:?}"))),
            },
            TyName::Bool => match next("bool")? {
                b @ Value::B(_) => b,
                other => return Err(unsupported(format!("a bool field given {other:?}"))),
            },
            TyName::Array(element, length) => Value::Array(
                (0..*length)
                    .map(|_| self.build(element, leaves))
                    .collect::<Result<_, _>>()?,
            ),
            TyName::Struct(name) => {
                let fields = self
                    .shared
                    .structs
                    .get(name)
                    .ok_or_else(|| unsupported(format!("no struct `{name}`")))?;
                Value::Struct(
                    name.clone(),
                    fields
                        .iter()
                        .map(|(field, ty)| Ok((field.clone(), self.build(ty, leaves)?)))
                        .collect::<Result<_, Error>>()?,
                )
            }
        })
    }
}

/// A scalar's operand text.
fn scalar(v: &Value) -> &str {
    match v {
        Value::F(s) | Value::U(s) | Value::I(s) | Value::B(s) => s,
        Value::Array(_) | Value::Struct(..) => "",
    }
}

/// One kernel: `.u64` global pointers and a trailing `.u32` item count, the
/// item index guarded by the count, then loads, calls and stores.
pub struct Entry<'a> {
    body: Body<'a>,
    name: String,
    params: Vec<String>,
    prologue: String,
    index: String,
}

impl<'a> Entry<'a> {
    /// A kernel named `name` taking the global pointers `pointers`, then the
    /// item count. Its item index runs over a grid in up to two dimensions.
    #[must_use]
    pub fn new(shared: &'a Shared, name: &str, pointers: &[&str], options: Options) -> Self {
        let mut body = Body {
            shared,
            options,
            code: String::new(),
            counts: [0; 4],
            numbered: HashMap::new(),
            active: Vec::new(),
            inlined: 0,
        };
        // Pointers are `<kernel>_p_<name>` and the count `<kernel>_n`, so no
        // pointer's name can clash with the count's.
        let mut params: Vec<String> = pointers
            .iter()
            .map(|p| format!("\t.param .u64 {name}_p_{p}"))
            .collect();
        params.push(format!("\t.param .u32 {name}_n"));
        let [block, width, thread, within, block_y, blocks_x, span, index, n] =
            std::array::from_fn(|_| body.fresh(Class::B32));
        let guard = body.fresh(Class::Pred);
        body.op(&format!("mov.u32 {block}, %ctaid.x"));
        body.op(&format!("mov.u32 {width}, %ntid.x"));
        body.op(&format!("mov.u32 {thread}, %tid.x"));
        body.op(&format!("mad.lo.u32 {within}, {block}, {width}, {thread}"));
        body.op(&format!("mov.u32 {block_y}, %ctaid.y"));
        body.op(&format!("mov.u32 {blocks_x}, %nctaid.x"));
        body.op(&format!("mul.lo.u32 {span}, {blocks_x}, {width}"));
        body.op(&format!("mad.lo.u32 {index}, {block_y}, {span}, {within}"));
        body.op(&format!("ld.param.u32 {n}, [{name}_n]"));
        body.op(&format!("setp.ge.u32 {guard}, {index}, {n}"));
        body.op(&format!("@{guard} bra $L_{name}_done"));
        let prologue = std::mem::take(&mut body.code);
        Self {
            body,
            name: name.to_string(),
            params,
            prologue,
            index,
        }
    }

    fn address(&mut self, pointer: &str, stride: u32, at_index: bool) -> String {
        let (raw, global) = (self.body.fresh(Class::B64), self.body.fresh(Class::B64));
        self.body
            .op(&format!("ld.param.u64 {raw}, [{}_p_{pointer}]", self.name));
        self.body.op(&format!("cvta.to.global.u64 {global}, {raw}"));
        if !at_index {
            return global;
        }
        let (offset, address) = (self.body.fresh(Class::B64), self.body.fresh(Class::B64));
        let index = self.index.clone();
        self.body
            .op(&format!("mul.wide.u32 {offset}, {index}, {}", stride * 4));
        self.body
            .op(&format!("add.s64 {address}, {global}, {offset}"));
        address
    }

    fn load_words(
        &mut self,
        pointer: &str,
        stride: u32,
        (first, count): (u32, u32),
        at_index: bool,
        unsigned: bool,
    ) -> Result<Vec<Value>, Error> {
        if first.checked_add(count).is_none_or(|end| end > stride) {
            return Err(unsupported(format!(
                "a load of words {first}..{} from a record of {stride}",
                u64::from(first) + u64::from(count)
            )));
        }
        let address = self.address(pointer, stride, at_index);
        Ok((first..first + count)
            .map(|k| {
                if unsigned {
                    let r = self.body.fresh(Class::B32);
                    self.body
                        .op(&format!("ld.global.u32 {r}, [{address}+{}]", k * 4));
                    Value::U(r)
                } else {
                    let r = self.body.fresh(Class::F32);
                    self.body
                        .op(&format!("ld.global.f32 {r}, [{address}+{}]", k * 4));
                    Value::F(r)
                }
            })
            .collect())
    }

    /// `count` f32s, from word `first` on, of this item's record of `stride`
    /// 4-byte words at `pointer`; or, with `at_index` false, of the one
    /// record there.
    ///
    /// # Errors
    /// [`Error::Ptx`] if the words run past the record.
    pub fn load(
        &mut self,
        pointer: &str,
        stride: u32,
        first: u32,
        count: u32,
        at_index: bool,
    ) -> Result<Vec<Value>, Error> {
        self.load_words(pointer, stride, (first, count), at_index, false)
    }

    /// [`Self::load`] of `u32`s.
    ///
    /// # Errors
    /// [`Error::Ptx`] if the words run past the record.
    pub fn load_u32(
        &mut self,
        pointer: &str,
        stride: u32,
        first: u32,
        count: u32,
        at_index: bool,
    ) -> Result<Vec<Value>, Error> {
        self.load_words(pointer, stride, (first, count), at_index, true)
    }

    /// Store `values`, 4-byte scalars, as this item's record of `stride`
    /// words.
    ///
    /// # Errors
    /// [`Error::Ptx`] if they run past the record, or one is a `bool` or an
    /// aggregate.
    pub fn store(&mut self, pointer: &str, stride: u32, values: &[Value]) -> Result<(), Error> {
        if values.len() > stride as usize {
            return Err(unsupported(format!(
                "a store of {} words into a record of {stride}",
                values.len()
            )));
        }
        let address = self.address(pointer, stride, true);
        for (k, v) in values.iter().enumerate() {
            let (instr, x) = match v {
                Value::F(x) => ("st.global.f32", self.body.f32_register(x)),
                Value::U(x) | Value::I(x) => ("st.global.u32", self.body.b32_register(x)),
                other => return Err(unsupported(format!("a store of {other:?}"))),
            };
            self.body
                .op(&format!("{instr} [{address}+{}], {x}", k * 4));
        }
        Ok(())
    }

    /// A struct value from its scalars, field by field in declared order,
    /// through array and struct fields; each scalar must be of its field's
    /// type, and there must be exactly enough.
    ///
    /// # Errors
    /// [`Error::Ptx`] if `name` is not a shared struct, a scalar is of the
    /// wrong type, or there are too few or too many.
    pub fn structure(&self, name: &str, leaves: Vec<Value>) -> Result<Value, Error> {
        let mut leaves = leaves.into_iter();
        let value = self
            .body
            .build(&TyName::Struct(name.to_string()), &mut leaves)?;
        let extra = leaves.len();
        if extra > 0 {
            return Err(unsupported(format!(
                "{extra} scalars too many for a `{name}`"
            )));
        }
        Ok(value)
    }

    /// Call the shared function `name`, inlined.
    ///
    /// # Errors
    /// [`Error::Ptx`] if there is no such function, it recurses, or its
    /// arguments do not fit it.
    pub fn call(&mut self, name: &str, args: Vec<Value>) -> Result<Value, Error> {
        self.body.call(name, args)
    }

    /// The calls inlined so far, counting nested ones.
    #[must_use]
    pub const fn inlined(&self) -> usize {
        self.body.inlined
    }

    /// The kernel's text.
    #[must_use]
    pub fn finish(self) -> String {
        format!(
            ".visible .entry {name}(\n{params}\n){tuning}\n{{\n{declarations}{prologue}{code}$L_{name}_done:\n\tret;\n}}\n",
            name = self.name,
            params = self.params.join(",\n"),
            tuning = self
                .body
                .options
                .maxnreg
                .map(|n| format!(" .maxnreg {n}"))
                .unwrap_or_default(),
            declarations = self.body.declarations(),
            prologue = self.prologue,
            code = self.body.code,
        )
    }
}
