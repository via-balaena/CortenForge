//! The typed form between the subset's front end ([`crate::front`]) and its
//! backends ([`crate::wgsl`], [`crate::ptx`]).
//!
//! It is the source after the front end's checks: every construct in it is in
//! the subset, every expression carries the type the front end tracked, and
//! the parentheses a position delimits on its own (an argument, a `let`
//! value, an `if` arm) are gone, while those the source wrote elsewhere stay
//! as [`Kind::Paren`]. A destructuring `let` is already a sequence of plain
//! ones.

/// A module: each source's items, in the sources' order.
pub struct Module {
    pub units: Vec<Unit>,
}

/// One source file's items.
pub struct Unit {
    pub path: String,
    pub items: Vec<Item>,
}

pub enum Item {
    Function(Function),
    Struct(Struct),
    Const(Const),
}

pub struct Function {
    pub docs: Vec<String>,
    pub name: String,
    pub params: Vec<(String, TyName)>,
    pub returns: TyName,
    pub body: Body,
}

pub struct Struct {
    pub docs: Vec<String>,
    pub name: String,
    pub fields: Vec<Field>,
}

pub struct Field {
    pub docs: Vec<String>,
    pub name: String,
    pub ty: TyName,
}

pub struct Const {
    pub docs: Vec<String>,
    pub name: String,
    pub ty: TyName,
    pub value: Expr,
}

/// A function's statements, then its value. A shared function's statements
/// are all [`Stmt::Let`]; a kernel's may be any.
pub struct Body {
    pub stmts: Vec<Stmt>,
    pub value: Value,
}

pub enum Stmt {
    Let(Let),
    /// `target = value`, or with an operator, `target op= value`.
    Assign {
        target: Place,
        op: Option<BinaryOp>,
        value: Expr,
    },
    /// `for var in start..end { body }`. With `unrolled`, both bounds are
    /// integer literals and the body is repeated once per value; otherwise the
    /// bounds are `u32`s known at run time and it is a loop.
    For {
        var: String,
        start: Expr,
        end: Expr,
        unrolled: bool,
        body: Vec<Self>,
    },
    /// `if condition { then } else { otherwise }` as a statement: one branch
    /// runs, the other does not.
    If {
        condition: Expr,
        then: Vec<Self>,
        otherwise: Vec<Self>,
    },
}

pub struct Let {
    pub name: String,
    /// The type the source wrote, if it wrote one.
    pub annotation: Option<TyName>,
    pub value: Value,
}

/// What an assignment writes: a binding, or an element of one.
pub enum Place {
    Name(String),
    /// An array element, at an index the unrolled loops make constant.
    Index(Box<Self>, Expr),
}

/// A statement's value, and whether the source wrote it as an array or struct
/// literal, which the WGSL backend breaks over lines when it is long.
pub struct Value {
    pub expr: Expr,
    pub literal: bool,
}

pub struct Expr {
    pub kind: Kind,
    pub ty: Ty,
}

pub enum Kind {
    /// A float literal's digits as written, without underscores or suffix.
    Float(String),
    /// An integer literal's digits, and its suffix.
    Int(String, IntSuffix),
    Bool(bool),
    /// A binding, a parameter or a constant.
    Name(String),
    /// Parentheses the source wrote where nothing else delimits.
    Paren(Box<Expr>),
    Binary(BinaryOp, Box<Expr>, Box<Expr>),
    Unary(UnaryOp, Box<Expr>),
    Call(String, Vec<Expr>),
    /// A method from the subset's table, by its Rust name.
    Method(String, Box<Expr>, Vec<Expr>),
    Field(Box<Expr>, String),
    /// An index into an array: an integer literal, or in a kernel an
    /// expression the unrolled loops make constant.
    Index(Box<Expr>, Box<Expr>),
    /// A kernel's read of a slice parameter at a `u32` known at run time
    /// (`slice[index as usize]`).
    Load(Box<Expr>, Box<Expr>),
    Array(Vec<Expr>),
    /// A struct literal's values, in the struct's declared order.
    Struct(String, Vec<Expr>),
    /// `if condition { then } else { otherwise }`.
    If(Box<Expr>, Box<Expr>, Box<Expr>),
    Cast(TyName, Box<Expr>),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IntSuffix {
    None,
    U32,
    I32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BinaryOp {
    Add,
    Sub,
    Mul,
    Div,
    Rem,
    And,
    Or,
    BitXor,
    BitAnd,
    BitOr,
    Shl,
    Shr,
    Eq,
    Lt,
    Le,
    Ne,
    Ge,
    Gt,
}

impl BinaryOp {
    /// Its spelling, the same in Rust and WGSL.
    pub const fn symbol(self) -> &'static str {
        match self {
            Self::Add => "+",
            Self::Sub => "-",
            Self::Mul => "*",
            Self::Div => "/",
            Self::Rem => "%",
            Self::And => "&&",
            Self::Or => "||",
            Self::BitXor => "^",
            Self::BitAnd => "&",
            Self::BitOr => "|",
            Self::Shl => "<<",
            Self::Shr => ">>",
            Self::Eq => "==",
            Self::Lt => "<",
            Self::Le => "<=",
            Self::Ne => "!=",
            Self::Ge => ">=",
            Self::Gt => ">",
        }
    }

    /// Whether it compares or combines booleans, giving a `bool`.
    pub const fn gives_bool(self) -> bool {
        matches!(
            self,
            Self::Eq | Self::Ne | Self::Lt | Self::Le | Self::Gt | Self::Ge | Self::And | Self::Or
        )
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UnaryOp {
    Neg,
    Not,
}

impl UnaryOp {
    pub const fn symbol(self) -> &'static str {
        match self {
            Self::Neg => "-",
            Self::Not => "!",
        }
    }
}

/// A type as the source names it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TyName {
    /// The scalar alias `R`.
    Real,
    U32,
    I32,
    Bool,
    Struct(String),
    Array(Box<Self>, usize),
    /// A kernel's read-only slice parameter, `&[T]`.
    Slice(Box<Self>),
}

/// An expression's type, as far as the front end tracks it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Ty {
    /// The scalar alias `R`.
    Real,
    U32,
    I32,
    Bool,
    /// Float literals, and operations on nothing else: Rust has not fixed
    /// the type yet, and falls back to `f64` if nothing does.
    FloatLiteral,
    /// Integer literals, and operations on nothing else.
    IntLiteral,
    Array(Box<Self>, usize),
    Struct(String),
    /// A kernel's slice parameter.
    Slice(Box<Self>),
    /// An unrolled loop's counter: a constant in each repetition.
    Counter,
    /// Anything not tracked; a backend's own checks see it.
    Unknown,
}

impl Ty {
    /// The type two operands (or two `if` arms) share.
    pub fn unify(left: &Self, right: &Self) -> Self {
        match (left, right) {
            (same, other) if same == other => same.clone(),
            (Self::FloatLiteral, Self::Real) | (Self::Real, Self::FloatLiteral) => Self::Real,
            (Self::IntLiteral, other) | (other, Self::IntLiteral)
                if matches!(other, Self::U32 | Self::I32 | Self::Counter) =>
            {
                other.clone()
            }
            (Self::Array(left, length), Self::Array(right, other_length))
                if length == other_length =>
            {
                Self::Array(Box::new(Self::unify(left, right)), *length)
            }
            _ => Self::Unknown,
        }
    }

    /// Whether Rust could still pick `f64` for part of a value of this type.
    pub fn holds_float_literal(&self) -> bool {
        match self {
            Self::FloatLiteral => true,
            Self::Array(element, _) => element.holds_float_literal(),
            _ => false,
        }
    }
}
