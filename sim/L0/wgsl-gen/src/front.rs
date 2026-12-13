//! The front end: a syntax-directed walk from `syn`'s tree to the typed IR
//! ([`crate::ir`]) that the backends print.
//!
//! Every construct outside the subset is refused where it is met, with its
//! line and column. The walk also tracks each expression's type, far enough
//! to refuse the places where Rust and WGSL would type or round a literal
//! differently. Other type errors are left to naga, which validates the whole
//! WGSL module afterwards.

use std::collections::{BTreeMap, BTreeSet};

use proc_macro2::Span;
use syn::spanned::Spanned;
use syn::{
    Attribute, BinOp, Block, Expr, ExprIf, Fields, FnArg, Item, ItemConst, ItemFn, ItemStruct, Lit,
    Local, Member, Pat, ReturnType, Stmt, Type, UnOp,
};

use crate::ir::{self, BinaryOp, IntSuffix, Kind, Ty, TyName, UnaryOp};
use crate::{Error, Source};

/// The methods the subset accepts, as `(Rust name, WGSL builtin, argument
/// count besides the receiver)`. `x.min(y)` becomes `min(x, y)`.
///
/// Left out on purpose: `round` and `signum`, whose Rust and WGSL
/// definitions differ (Rust rounds half away from zero, WGSL to even;
/// `signum(0.0)` is 1 in Rust and `sign(0.0)` is 0 in WGSL), and `mul_add`,
/// which Rust defines with one rounding and WGSL's `fma` does not. The
/// trigonometric, exponential and logarithmic functions are left out too:
/// WGSL bounds their accuracy loosely, and neither the CPU's nor a GPU's
/// equals another's, so the shared math writes the ones it needs in the
/// subset (`ln`, in `sim-soft-explicit`'s `material.rs`).
pub const METHODS: &[(&str, &str, usize)] = &[
    ("abs", "abs", 0),
    ("sqrt", "sqrt", 0),
    ("floor", "floor", 0),
    ("min", "min", 1),
    ("max", "max", 1),
    ("clamp", "clamp", 2),
];

/// Names the emitted WGSL relies on meaning the builtin. A source item or
/// binding with one of these names would silently capture the call.
const BUILTINS_USED: &[&str] = &["select", "array", "f32", "u32", "i32", "bool"];

/// The characters that end a WGSL line comment in naga's lexer.
const ENDS_A_COMMENT: [char; 7] = [
    '\n', '\u{b}', '\u{c}', '\r', '\u{85}', '\u{2028}', '\u{2029}',
];

/// The prefix of the names the translator gives its own temporaries.
const TEMPORARY: &str = "destructured_";

/// What every function can see: the sources' items.
#[derive(Default)]
struct Tables {
    /// Every item name, so the translator's temporaries avoid them.
    items: BTreeSet<String>,
    /// Each struct's fields, in declared order.
    structs: BTreeMap<String, Vec<(String, Ty)>>,
    /// Each function's return type.
    functions: BTreeMap<String, Ty>,
    /// Each constant's type.
    constants: BTreeMap<String, Ty>,
}

/// The IR for `sources`, every one of them inside the subset.
pub fn lower(sources: &[Source<'_>]) -> Result<ir::Module, Error> {
    if sources.is_empty() {
        return Err(Error::NoSources);
    }
    let files = sources
        .iter()
        .map(|source| {
            let file =
                syn::parse_file(source.text).map_err(|e| refusal(source.path, e.span(), &e))?;
            // Inner attributes (`#![cfg(…)]`) would apply to the whole file.
            file.attrs.first().map_or_else(
                || Ok(file.clone()),
                |attr| {
                    Err(refusal(
                        source.path,
                        attr.span(),
                        &"attributes are allowed only on items, struct fields and `let` statements",
                    ))
                },
            )
        })
        .collect::<Result<Vec<_>, _>>()?;
    let tables = tables(sources, &files)?;

    let mut units = Vec::new();
    for (source, file) in sources.iter().zip(&files) {
        let translator = Translator {
            path: source.path,
            tables: &tables,
        };
        let items = file
            .items
            .iter()
            .map(|item| translator.item(item))
            .collect::<Result<_, _>>()?;
        units.push(ir::Unit {
            path: source.path.to_string(),
            items,
        });
    }
    Ok(ir::Module { units })
}

/// The item tables, in two passes: struct names first, since field,
/// parameter and return types may name them.
fn tables(sources: &[Source<'_>], files: &[syn::File]) -> Result<Tables, Error> {
    let mut tables = Tables::default();
    for (source, file) in sources.iter().zip(files) {
        for item in &file.items {
            let ident = match item {
                Item::Struct(s) => &s.ident,
                Item::Fn(f) => &f.sig.ident,
                Item::Const(c) => &c.ident,
                _ => continue,
            };
            let name = ident.to_string();
            if !tables.items.insert(name.clone()) {
                return Err(refusal(
                    source.path,
                    ident.span(),
                    &format!("`{name}` is declared twice"),
                ));
            }
            if let Item::Struct(_) = item {
                tables.structs.insert(name, Vec::new());
            }
        }
    }
    let mut structs = BTreeMap::new();
    let mut functions = BTreeMap::new();
    let mut constants = BTreeMap::new();
    for (source, file) in sources.iter().zip(files) {
        let translator = Translator {
            path: source.path,
            tables: &tables,
        };
        for item in &file.items {
            match item {
                // A generic item is refused when it is translated; its types
                // are not read here.
                Item::Struct(s) if s.generics.params.is_empty() => {
                    let mut fields = Vec::new();
                    for field in &s.fields {
                        if let Some(ident) = &field.ident {
                            fields.push((ident.to_string(), translator.ty(&field.ty)?.1));
                        }
                    }
                    structs.insert(s.ident.to_string(), fields);
                }
                Item::Fn(f) if f.sig.generics.params.is_empty() => {
                    if let ReturnType::Type(_, returns) = &f.sig.output {
                        functions.insert(f.sig.ident.to_string(), translator.ty(returns)?.1);
                    }
                }
                Item::Const(c) => {
                    constants.insert(c.ident.to_string(), translator.ty(&c.ty)?.1);
                }
                _ => {}
            }
        }
    }
    tables.structs = structs;
    tables.functions = functions;
    tables.constants = constants;
    Ok(tables)
}

fn refusal(path: &str, span: Span, message: &dyn std::fmt::Display) -> Error {
    let start = span.start();
    Error::Refused {
        path: path.to_string(),
        line: start.line,
        column: start.column + 1,
        message: message.to_string(),
    }
}

struct Translator<'a> {
    path: &'a str,
    tables: &'a Tables,
}

/// The names bound in one function and their types. WGSL forbids
/// redeclaring a name in one scope.
#[derive(Default)]
struct Scope {
    names: BTreeMap<String, Ty>,
}

/// Where an attribute sits, which decides the attributes allowed on it.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Site {
    Function,
    Struct,
    Field,
    Constant,
    Statement,
}

const fn expr(kind: Kind, ty: Ty) -> ir::Expr {
    ir::Expr { kind, ty }
}

impl Translator<'_> {
    fn refuse(&self, span: Span, message: impl std::fmt::Display) -> Error {
        refusal(self.path, span, &message)
    }

    // ---- items ----

    fn item(&self, item: &Item) -> Result<ir::Item, Error> {
        match item {
            Item::Fn(f) => self.function(f).map(ir::Item::Function),
            Item::Struct(s) => self.structure(s).map(ir::Item::Struct),
            Item::Const(c) => self.constant(c).map(ir::Item::Const),
            other => Err(self.refuse(
                other.span(),
                "only `fn`, `struct` and `const` items are in the subset",
            )),
        }
    }

    /// Checks `attrs` for `site` and returns the doc-comment lines. `anchor`
    /// locates a refusal when there is no attribute to point at.
    fn attributes(
        &self,
        attrs: &[Attribute],
        site: Site,
        anchor: Span,
    ) -> Result<Vec<String>, Error> {
        let mut docs = Vec::new();
        let mut repr_c = false;
        for attr in attrs {
            let name = attr
                .path()
                .get_ident()
                .map(ToString::to_string)
                .unwrap_or_default();
            match name.as_str() {
                "doc" if site != Site::Statement => {
                    if let syn::Meta::NameValue(nv) = &attr.meta
                        && let Expr::Lit(lit) = &nv.value
                        && let Lit::Str(text) = &lit.lit
                    {
                        // Split at every character that ends a WGSL comment
                        // (naga's lexer), so no part of a doc string leaves it.
                        let text = text.value().replace("\r\n", "\n");
                        for line in text.split(ENDS_A_COMMENT) {
                            docs.push(line.strip_prefix(' ').unwrap_or(line).to_string());
                        }
                    }
                }
                "allow" | "expect" => {}
                "must_use" | "inline" if site == Site::Function => {}
                "derive" if site == Site::Struct => {}
                "repr" if site == Site::Struct => {
                    let is_c = attr
                        .parse_args::<syn::Ident>()
                        .is_ok_and(|ident| ident == "C");
                    if !is_c {
                        return Err(self.refuse(attr.span(), "only `#[repr(C)]` is in the subset"));
                    }
                    repr_c = true;
                }
                _ => {
                    return Err(self.refuse(
                        attr.span(),
                        "this attribute is not in the subset: it could make the Rust and the \
                         WGSL differ",
                    ));
                }
            }
        }
        if site == Site::Struct && !repr_c {
            return Err(self.refuse(
                anchor,
                "a shared struct needs `#[repr(C)]`, so its layout is the one the GPU reads",
            ));
        }
        Ok(docs)
    }

    /// Refuses any attribute where the subset takes none: on expressions,
    /// parameters, patterns and the fields of a struct literal. A `#[cfg]`
    /// there would remove code from the Rust and not from the WGSL.
    fn no_attributes(&self, attrs: &[Attribute]) -> Result<(), Error> {
        attrs.first().map_or(Ok(()), |attr| {
            Err(self.refuse(
                attr.span(),
                "attributes are allowed only on items, struct fields and `let` statements",
            ))
        })
    }

    fn declare_item_name(&self, ident: &syn::Ident) -> Result<String, Error> {
        let name = ident.to_string();
        if BUILTINS_USED.contains(&name.as_str()) || METHODS.iter().any(|m| m.1 == name) {
            return Err(self.refuse(
                ident.span(),
                format!("`{name}` is a WGSL builtin the translation calls; rename it"),
            ));
        }
        Ok(name)
    }

    fn function(&self, f: &ItemFn) -> Result<ir::Function, Error> {
        let docs = self.attributes(&f.attrs, Site::Function, f.sig.ident.span())?;
        let sig = &f.sig;
        if sig.asyncness.is_some() || sig.unsafety.is_some() || sig.abi.is_some() {
            return Err(self.refuse(
                sig.span(),
                "`async`, `unsafe` and `extern` functions are not in the subset",
            ));
        }
        if !sig.generics.params.is_empty() || sig.generics.where_clause.is_some() {
            return Err(self.refuse(
                sig.generics.span(),
                "generics are not in the subset: write against `R`",
            ));
        }
        let name = self.declare_item_name(&sig.ident)?;
        let mut scope = Scope::default();
        let mut params = Vec::new();
        for input in &sig.inputs {
            match input {
                FnArg::Receiver(r) => {
                    return Err(self.refuse(r.span(), "`self` is not in the subset: pass values"));
                }
                FnArg::Typed(typed) => {
                    self.no_attributes(&typed.attrs)?;
                    let (named, ty) = self.ty(&typed.ty)?;
                    let param = self.binding(&typed.pat, ty, &mut scope)?;
                    params.push((param, named));
                }
            }
        }
        let ReturnType::Type(_, returns) = &sig.output else {
            return Err(self.refuse(
                sig.span(),
                "a shared function must return a value: it has no side effects",
            ));
        };
        let returns = self.ty(returns)?.0;
        let body = self.body(&f.block, &mut scope)?;
        Ok(ir::Function {
            docs,
            name,
            params,
            returns,
            body,
        })
    }

    fn structure(&self, s: &ItemStruct) -> Result<ir::Struct, Error> {
        let docs = self.attributes(&s.attrs, Site::Struct, s.ident.span())?;
        if !s.generics.params.is_empty() {
            return Err(self.refuse(s.generics.span(), "generic structs are not in the subset"));
        }
        let name = self.declare_item_name(&s.ident)?;
        let Fields::Named(fields) = &s.fields else {
            return Err(self.refuse(s.ident.span(), "a shared struct needs named fields"));
        };
        let mut out = Vec::new();
        for field in &fields.named {
            let docs = self.attributes(&field.attrs, Site::Field, field.span())?;
            let ident = field
                .ident
                .as_ref()
                .ok_or_else(|| self.refuse(field.span(), "a shared struct needs named fields"))?;
            out.push(ir::Field {
                docs,
                name: ident.to_string(),
                ty: self.ty(&field.ty)?.0,
            });
        }
        Ok(ir::Struct {
            docs,
            name,
            fields: out,
        })
    }

    fn constant(&self, c: &ItemConst) -> Result<ir::Const, Error> {
        let docs = self.attributes(&c.attrs, Site::Constant, c.ident.span())?;
        let name = self.declare_item_name(&c.ident)?;
        let value = self.expr(&c.expr, &Scope::default())?;
        Ok(ir::Const {
            docs,
            name,
            ty: self.ty(&c.ty)?.0,
            value,
        })
    }

    // ---- statements ----

    fn body(&self, block: &Block, scope: &mut Scope) -> Result<ir::Body, Error> {
        let Some((last, statements)) = block.stmts.split_last() else {
            return Err(self.refuse(block.span(), "an empty body has no value"));
        };
        let mut lets = Vec::new();
        for stmt in statements {
            match stmt {
                Stmt::Local(local) => lets.extend(self.local(local, scope)?),
                Stmt::Expr(e, _) => {
                    return Err(self.refuse(
                        e.span(),
                        "only `let` bindings may come before the final expression",
                    ));
                }
                other => {
                    return Err(self.refuse(
                        other.span(),
                        "nested items and macros are not in the subset",
                    ));
                }
            }
        }
        match last {
            Stmt::Expr(e, None) => Ok(ir::Body {
                lets,
                value: self.statement_value(e, scope)?,
            }),
            other => Err(self.refuse(
                other.span(),
                "the body must end in an expression without `;`: the function's value",
            )),
        }
    }

    fn local(&self, local: &Local, scope: &mut Scope) -> Result<Vec<ir::Let>, Error> {
        self.attributes(&local.attrs, Site::Statement, local.span())?;
        let Some(init) = &local.init else {
            return Err(self.refuse(
                local.span(),
                "a `let` needs a value: nothing is assigned later",
            ));
        };
        if let Some((_, diverge)) = &init.diverge {
            return Err(self.refuse(diverge.span(), "`let … else` is not in the subset"));
        }
        let value = self.statement_value(&init.expr, scope)?;
        let ty = value.expr.ty.clone();
        let unpinned = |span: Span| {
            self.refuse(
                span,
                "this `let` holds only literals, so give it a type (`let x: R = …`): \
                 unconstrained, Rust makes it f64 and WGSL makes it f32",
            )
        };
        let mut lets = Vec::new();
        match &local.pat {
            Pat::Ident(_) => {
                if ty.holds_float_literal() {
                    return Err(unpinned(local.pat.span()));
                }
                let name = self.binding(&local.pat, ty, scope)?;
                lets.push(ir::Let {
                    name,
                    annotation: None,
                    value,
                });
            }
            Pat::Type(typed) => {
                self.no_attributes(&typed.attrs)?;
                let (named, declared) = self.ty(&typed.ty)?;
                let name = self.binding(&typed.pat, declared, scope)?;
                lets.push(ir::Let {
                    name,
                    annotation: Some(named),
                    value,
                });
            }
            Pat::Slice(slice) => {
                self.no_attributes(&slice.attrs)?;
                if ty.holds_float_literal() {
                    return Err(unpinned(local.pat.span()));
                }
                let element = match &ty {
                    Ty::Array(element, _) => element.as_ref().clone(),
                    _ => Ty::Unknown,
                };
                // A name, or a field of one, is indexed in place; anything
                // else is bound once, so it is not evaluated once per element.
                let place = is_place(&init.expr);
                let base = if place {
                    value.expr
                } else {
                    let temporary = self.temporary(scope);
                    self.declare(&temporary, local.span(), ty.clone(), scope)?;
                    lets.push(ir::Let {
                        name: temporary.clone(),
                        annotation: None,
                        value,
                    });
                    expr(Kind::Name(temporary), ty)
                };
                for (index, element_pattern) in slice.elems.iter().enumerate() {
                    if let Pat::Wild(wild) = element_pattern {
                        self.no_attributes(&wild.attrs)?;
                        continue;
                    }
                    let name = self.binding(element_pattern, element.clone(), scope)?;
                    lets.push(ir::Let {
                        name,
                        annotation: None,
                        value: ir::Value {
                            expr: expr(
                                Kind::Index(Box::new(clone_expr(&base)), index.to_string()),
                                element.clone(),
                            ),
                            literal: false,
                        },
                    });
                }
            }
            other => {
                return Err(self.refuse(
                    other.span(),
                    "only `let name`, `let name: T` and `let [a, b, …]` bindings are in the subset",
                ));
            }
        }
        Ok(lets)
    }

    /// A name for a translator temporary that no item or binding uses.
    fn temporary(&self, scope: &Scope) -> String {
        // One more candidate than names in use, so one is always free.
        (1..=scope.names.len() + self.tables.items.len() + 1)
            .map(|n| format!("{TEMPORARY}{n}"))
            .find(|name| !scope.names.contains_key(name) && !self.tables.items.contains(name))
            .unwrap_or_default()
    }

    /// A plain name pattern of type `ty`, declared in `scope`.
    fn binding(&self, pat: &Pat, ty: Ty, scope: &mut Scope) -> Result<String, Error> {
        let Pat::Ident(ident) = pat else {
            return Err(self.refuse(pat.span(), "only a plain name can be bound here"));
        };
        self.no_attributes(&ident.attrs)?;
        if let Some(mutability) = &ident.mutability {
            return Err(self.refuse(
                mutability.span(),
                "`mut` is not in the subset: nothing is mutated",
            ));
        }
        if ident.by_ref.is_some() || ident.subpat.is_some() {
            return Err(self.refuse(ident.span(), "only a plain name can be bound here"));
        }
        let name = ident.ident.to_string();
        self.declare(&name, ident.span(), ty, scope)?;
        Ok(name)
    }

    fn declare(&self, name: &str, span: Span, ty: Ty, scope: &mut Scope) -> Result<(), Error> {
        if BUILTINS_USED.contains(&name) || METHODS.iter().any(|m| m.1 == name) {
            return Err(self.refuse(
                span,
                format!("`{name}` is a WGSL builtin the translation calls; rename it"),
            ));
        }
        if scope.names.insert(name.to_string(), ty).is_some() {
            return Err(self.refuse(
                span,
                format!("`{name}` is already bound in this function, and WGSL cannot redeclare it"),
            ));
        }
        Ok(())
    }

    // ---- expressions ----

    fn expr(&self, e: &Expr, scope: &Scope) -> Result<ir::Expr, Error> {
        self.no_attributes(expression_attributes(e))?;
        match e {
            Expr::Lit(lit) => self.literal(&lit.lit),
            Expr::Path(path) => {
                let name = self.name(path)?;
                let ty = scope
                    .names
                    .get(&name)
                    .or_else(|| self.tables.constants.get(&name))
                    .cloned()
                    .unwrap_or(Ty::Unknown);
                Ok(expr(Kind::Name(name), ty))
            }
            Expr::Paren(inner) => {
                let inner = self.expr(&inner.expr, scope)?;
                let ty = inner.ty.clone();
                Ok(expr(Kind::Paren(Box::new(inner)), ty))
            }
            Expr::Binary(binary) => self.binary(binary, scope),
            Expr::Unary(unary) => self.unary(unary, scope),
            Expr::Call(call) => self.call(call, scope),
            Expr::MethodCall(call) => self.method(call, scope),
            Expr::Field(field) => self.field(field, scope),
            Expr::Index(index) => self.index(index, scope),
            Expr::Array(array) => {
                if array.elems.is_empty() {
                    return Err(self.refuse(array.span(), "an empty array has no WGSL type"));
                }
                let elements = self.arguments(array.elems.iter(), scope)?;
                let ty = elements
                    .iter()
                    .map(|element| element.ty.clone())
                    .reduce(|a, b| Ty::unify(&a, &b))
                    .unwrap_or(Ty::Unknown);
                let length = elements.len();
                Ok(expr(Kind::Array(elements), Ty::Array(Box::new(ty), length)))
            }
            Expr::Struct(literal) => {
                let (name, values) = self.struct_arguments(literal, scope)?;
                Ok(expr(Kind::Struct(name.clone(), values), Ty::Struct(name)))
            }
            Expr::If(conditional) => self.conditional(conditional, scope),
            Expr::Cast(cast) => self.cast(cast, scope),
            _ => Err(self.refused(e)),
        }
    }

    fn binary(&self, binary: &syn::ExprBinary, scope: &Scope) -> Result<ir::Expr, Error> {
        let op = binary_operator(&binary.op).ok_or_else(|| {
            self.refuse(
                binary.op.span(),
                "compound assignment is mutation, which is not in the subset",
            )
        })?;
        let left = self.expr(&binary.left, scope)?;
        let right = self.expr(&binary.right, scope)?;
        let float = |ty: &Ty| matches!(ty, Ty::Real | Ty::FloatLiteral);
        if op == BinaryOp::Rem && (float(&left.ty) || float(&right.ty)) {
            return Err(self.refuse(
                binary.span(),
                "`%` on floats is not in the subset: Rust computes an exact remainder, WGSL \
                 `x - y * trunc(x / y)`",
            ));
        }
        if left.ty == Ty::FloatLiteral && right.ty == Ty::FloatLiteral {
            return Err(self.refuse(
                binary.span(),
                "an operation on float literals alone: Rust may type it f64, WGSL f32, and \
                 they fold it differently; write its value as one literal, or name its type",
            ));
        }
        let ty = if op.gives_bool() {
            Ty::Bool
        } else if matches!(op, BinaryOp::Shl | BinaryOp::Shr) {
            left.ty.clone()
        } else {
            Ty::unify(&left.ty, &right.ty)
        };
        Ok(expr(
            Kind::Binary(op, Box::new(left), Box::new(right)),
            ty,
        ))
    }

    fn unary(&self, unary: &syn::ExprUnary, scope: &Scope) -> Result<ir::Expr, Error> {
        let op = match unary.op {
            UnOp::Neg(_) => UnaryOp::Neg,
            UnOp::Not(_) => UnaryOp::Not,
            _ => return Err(self.refuse(unary.span(), "dereferencing is not in the subset")),
        };
        let operand = self.expr(&unary.expr, scope)?;
        let ty = operand.ty.clone();
        Ok(expr(Kind::Unary(op, Box::new(operand)), ty))
    }

    fn call(&self, call: &syn::ExprCall, scope: &Scope) -> Result<ir::Expr, Error> {
        let Expr::Path(path) = call.func.as_ref() else {
            return Err(self.refuse(
                call.func.span(),
                "only a function named directly can be called",
            ));
        };
        self.no_attributes(&path.attrs)?;
        let name = self.name(path)?;
        let arguments = self.arguments(call.args.iter(), scope)?;
        let ty = self
            .tables
            .functions
            .get(&name)
            .cloned()
            .unwrap_or(Ty::Unknown);
        Ok(expr(Kind::Call(name, arguments), ty))
    }

    fn method(&self, call: &syn::ExprMethodCall, scope: &Scope) -> Result<ir::Expr, Error> {
        if call.turbofish.is_some() {
            return Err(self.refuse(call.span(), "turbofish is not in the subset"));
        }
        let method = call.method.to_string();
        let Some((_, _, arity)) = METHODS.iter().find(|m| m.0 == method) else {
            let known: Vec<&str> = METHODS.iter().map(|m| m.0).collect();
            return Err(self.refuse(
                call.method.span(),
                format!(
                    "`.{method}()` is not in the subset's method table ({})",
                    known.join(", ")
                ),
            ));
        };
        if call.args.len() != *arity {
            return Err(self.refuse(
                call.span(),
                format!("`.{method}()` takes {arity} argument(s) besides its receiver"),
            ));
        }
        let receiver = self.delimited(&call.receiver, scope)?;
        let arguments = self.arguments(call.args.iter(), scope)?;
        let ty = arguments.iter().fold(receiver.ty.clone(), |ty, argument| {
            Ty::unify(&ty, &argument.ty)
        });
        Ok(expr(
            Kind::Method(method, Box::new(receiver), arguments),
            ty,
        ))
    }

    fn field(&self, field: &syn::ExprField, scope: &Scope) -> Result<ir::Expr, Error> {
        let Member::Named(member) = &field.member else {
            return Err(self.refuse(field.span(), "tuple fields are not in the subset"));
        };
        let base = self.expr(&field.base, scope)?;
        let ty = match &base.ty {
            Ty::Struct(name) => self
                .tables
                .structs
                .get(name)
                .and_then(|fields| fields.iter().find(|(f, _)| member == f))
                .map_or(Ty::Unknown, |(_, ty)| ty.clone()),
            _ => Ty::Unknown,
        };
        Ok(expr(Kind::Field(Box::new(base), member.to_string()), ty))
    }

    fn index(&self, index: &syn::ExprIndex, scope: &Scope) -> Result<ir::Expr, Error> {
        let Expr::Lit(syn::ExprLit {
            lit: Lit::Int(position),
            attrs,
        }) = index.index.as_ref()
        else {
            return Err(self.refuse(
                index.index.span(),
                "an index must be an integer literal: a runtime index is storage access, \
                 which belongs to the executor",
            ));
        };
        self.no_attributes(attrs)?;
        let base = self.expr(&index.expr, scope)?;
        let ty = match &base.ty {
            Ty::Array(element, _) => element.as_ref().clone(),
            _ => Ty::Unknown,
        };
        Ok(expr(
            Kind::Index(Box::new(base), position.base10_digits().to_string()),
            ty,
        ))
    }

    fn cast(&self, cast: &syn::ExprCast, scope: &Scope) -> Result<ir::Expr, Error> {
        let (target, ty) = self.ty(&cast.ty)?;
        let operand = self.delimited(&cast.expr, scope)?;
        let allowed = match ty {
            // To `R` only from an integer: a float literal cast to `R` is
            // `f64` in Rust first.
            Ty::Real => matches!(operand.ty, Ty::U32 | Ty::I32 | Ty::Unknown),
            Ty::U32 | Ty::I32 => matches!(
                operand.ty,
                Ty::Real | Ty::U32 | Ty::I32 | Ty::IntLiteral | Ty::Unknown
            ),
            _ => {
                return Err(self.refuse(cast.ty.span(), "a cast must be to `R`, `u32` or `i32`"));
            }
        };
        if !allowed {
            return Err(self.refuse(
                cast.span(),
                "this cast is not in the subset: cast to `R` only from `u32` or `i32`, and \
                 never cast a float literal (Rust would read it as f64)",
            ));
        }
        Ok(expr(Kind::Cast(target, Box::new(operand)), ty))
    }

    /// The refusal for an expression outside the subset.
    fn refused(&self, e: &Expr) -> Error {
        let message = match e {
            Expr::ForLoop(_) | Expr::While(_) | Expr::Loop(_) => {
                "loops are not in the subset: shared math is written loop-free (plan §13d rule 1)"
            }
            Expr::Assign(_) => "assignment is mutation, which is not in the subset",
            Expr::Match(_) => "`match` is not in the subset: use `if`/`else`",
            Expr::Return(_) => "`return` is not in the subset: end the body in its value",
            Expr::Closure(_) => "closures are not in the subset",
            Expr::Macro(_) => "macros are not in the subset",
            Expr::Reference(_) => "references are not in the subset: pass values",
            _ => "this expression is not in the subset",
        };
        self.refuse(e.span(), message)
    }

    fn arguments<'e>(
        &self,
        args: impl Iterator<Item = &'e Expr>,
        scope: &Scope,
    ) -> Result<Vec<ir::Expr>, Error> {
        args.map(|a| self.delimited(a, scope)).collect()
    }

    fn literal(&self, lit: &Lit) -> Result<ir::Expr, Error> {
        match lit {
            Lit::Float(float) => {
                if !float.suffix().is_empty() {
                    return Err(self.refuse(
                        float.span(),
                        "a float literal takes no suffix: its type is `R`",
                    ));
                }
                Ok(expr(
                    Kind::Float(float.base10_digits().to_string()),
                    Ty::FloatLiteral,
                ))
            }
            Lit::Int(int) => {
                let digits = int.base10_digits().to_string();
                let (suffix, ty) = match int.suffix() {
                    "" => (IntSuffix::None, Ty::IntLiteral),
                    "u32" => (IntSuffix::U32, Ty::U32),
                    "i32" => (IntSuffix::I32, Ty::I32),
                    _ => {
                        return Err(self.refuse(
                            int.span(),
                            "an integer literal must be untyped, `u32` or `i32`",
                        ));
                    }
                };
                Ok(expr(Kind::Int(digits, suffix), ty))
            }
            Lit::Bool(b) => Ok(expr(Kind::Bool(b.value), Ty::Bool)),
            other => Err(self.refuse(
                other.span(),
                "only numbers and booleans are literals in the subset",
            )),
        }
    }

    /// A value named by a single identifier.
    fn name(&self, path: &syn::ExprPath) -> Result<String, Error> {
        let single = path.qself.is_none()
            && path.path.leading_colon.is_none()
            && path.path.segments.len() == 1
            && path.path.segments[0].arguments.is_empty();
        if !single {
            return Err(self.refuse(
                path.span(),
                "only a plain name is in the subset: shared math has one namespace, as WGSL does",
            ));
        }
        let name = path.path.segments[0].ident.to_string();
        match name.as_str() {
            "self" => Err(self.refuse(path.span(), "`self` is not in the subset: pass values")),
            "R" => Err(self.refuse(path.span(), "`R` is a type, not a value")),
            _ => Ok(name),
        }
    }

    /// A struct literal's name and its field values in declared order.
    fn struct_arguments(
        &self,
        literal: &syn::ExprStruct,
        scope: &Scope,
    ) -> Result<(String, Vec<ir::Expr>), Error> {
        if let Some(rest) = &literal.rest {
            return Err(self.refuse(
                rest.span(),
                "`..base` is not in the subset: name every field",
            ));
        }
        let name = literal
            .path
            .get_ident()
            .map(ToString::to_string)
            .unwrap_or_default();
        let Some(order) = self.tables.structs.get(&name) else {
            return Err(self.refuse(
                literal.path.span(),
                "only a struct declared in the sources can be built",
            ));
        };
        let mut values = BTreeMap::new();
        for field in &literal.fields {
            self.no_attributes(&field.attrs)?;
            let Member::Named(member) = &field.member else {
                return Err(self.refuse(field.span(), "tuple fields are not in the subset"));
            };
            values.insert(member.to_string(), self.delimited(&field.expr, scope)?);
        }
        let mut arguments = Vec::new();
        for (field, _) in order {
            let value = values.remove(field).ok_or_else(|| {
                self.refuse(
                    literal.span(),
                    format!("field `{field}` of `{name}` is missing"),
                )
            })?;
            arguments.push(value);
        }
        Ok((name, arguments))
    }

    /// `e` where its position already delimits it (an argument, a `let`
    /// value, a returned value), so redundant outer parentheses are dropped.
    fn delimited(&self, mut e: &Expr, scope: &Scope) -> Result<ir::Expr, Error> {
        while let Expr::Paren(inner) = e {
            self.no_attributes(&inner.attrs)?;
            e = &inner.expr;
        }
        self.expr(e, scope)
    }

    /// A statement's value: delimited, and marked when the source wrote it as
    /// an array or struct literal.
    fn statement_value(&self, e: &Expr, scope: &Scope) -> Result<ir::Value, Error> {
        Ok(ir::Value {
            expr: self.delimited(e, scope)?,
            literal: matches!(e, Expr::Array(_) | Expr::Struct(_)),
        })
    }

    fn conditional(&self, conditional: &ExprIf, scope: &Scope) -> Result<ir::Expr, Error> {
        let condition = self.delimited(&conditional.cond, scope)?;
        let then = self.branch(&conditional.then_branch, scope)?;
        let Some((_, otherwise)) = &conditional.else_branch else {
            return Err(self.refuse(
                conditional.span(),
                "an `if` needs an `else`: in the subset it is an expression",
            ));
        };
        let otherwise = match otherwise.as_ref() {
            Expr::Block(block) if block.attrs.is_empty() && block.label.is_none() => {
                self.branch(&block.block, scope)?
            }
            Expr::If(nested) => self.conditional(nested, scope)?,
            other => return Err(self.refuse(other.span(), "this `else` is not in the subset")),
        };
        let ty = Ty::unify(&then.ty, &otherwise.ty);
        Ok(expr(
            Kind::If(Box::new(condition), Box::new(then), Box::new(otherwise)),
            ty,
        ))
    }

    /// An `if` arm: a block holding one expression.
    fn branch(&self, block: &Block, scope: &Scope) -> Result<ir::Expr, Error> {
        match block.stmts.as_slice() {
            [Stmt::Expr(e, None)] => self.delimited(e, scope),
            _ => Err(self.refuse(
                block.span(),
                "an `if` arm must be a single expression: both arms become WGSL `select` operands",
            )),
        }
    }

    // ---- types ----

    /// A type as the IR names it, and its tracked type.
    fn ty(&self, ty: &Type) -> Result<(TyName, Ty), Error> {
        match ty {
            Type::Path(path)
                if path.qself.is_none()
                    && path.path.segments.len() == 1
                    && path.path.segments[0].arguments.is_empty() =>
            {
                let name = path.path.segments[0].ident.to_string();
                match name.as_str() {
                    "R" => Ok((TyName::Real, Ty::Real)),
                    "u32" => Ok((TyName::U32, Ty::U32)),
                    "i32" => Ok((TyName::I32, Ty::I32)),
                    "bool" => Ok((TyName::Bool, Ty::Bool)),
                    "f32" | "f64" => Err(self.refuse(
                        ty.span(),
                        format!("`{name}` is not in the subset: write `R`, or the f32 and f64 builds differ"),
                    )),
                    _ if self.tables.structs.contains_key(&name) => {
                        Ok((TyName::Struct(name.clone()), Ty::Struct(name)))
                    }
                    _ => Err(self.refuse(ty.span(), format!("type `{name}` is not in the subset"))),
                }
            }
            Type::Array(array) => {
                let length = match &array.len {
                    Expr::Lit(syn::ExprLit {
                        lit: Lit::Int(len),
                        attrs,
                    }) => {
                        self.no_attributes(attrs)?;
                        len.base10_parse::<usize>().ok()
                    }
                    _ => None,
                };
                let Some(length) = length else {
                    return Err(self.refuse(
                        array.len.span(),
                        "an array length must be an integer literal",
                    ));
                };
                let (element, element_ty) = self.ty(&array.elem)?;
                Ok((
                    TyName::Array(Box::new(element), length),
                    Ty::Array(Box::new(element_ty), length),
                ))
            }
            Type::Paren(inner) => self.ty(&inner.elem),
            other => Err(self.refuse(other.span(), "this type is not in the subset")),
        }
    }
}

/// Whether `e` is a name, or a field of one: cheap and pure to repeat.
fn is_place(e: &Expr) -> bool {
    match e {
        Expr::Path(_) => true,
        Expr::Field(field) => is_place(&field.base),
        _ => false,
    }
}

/// A copy of a place expression (a name, or fields of one), which a
/// destructuring `let` indexes once per element.
fn clone_expr(e: &ir::Expr) -> ir::Expr {
    let kind = match &e.kind {
        Kind::Name(name) => Kind::Name(name.clone()),
        Kind::Field(base, member) => Kind::Field(Box::new(clone_expr(base)), member.clone()),
        // `is_place` admits only names and fields; a temporary is a name.
        _ => Kind::Name(String::new()),
    };
    expr(kind, e.ty.clone())
}

/// The attributes an expression the subset handles can carry.
fn expression_attributes(e: &Expr) -> &[Attribute] {
    match e {
        Expr::Lit(x) => &x.attrs,
        Expr::Path(x) => &x.attrs,
        Expr::Paren(x) => &x.attrs,
        Expr::Binary(x) => &x.attrs,
        Expr::Unary(x) => &x.attrs,
        Expr::Call(x) => &x.attrs,
        Expr::MethodCall(x) => &x.attrs,
        Expr::Field(x) => &x.attrs,
        Expr::Index(x) => &x.attrs,
        Expr::Array(x) => &x.attrs,
        Expr::Struct(x) => &x.attrs,
        Expr::If(x) => &x.attrs,
        Expr::Cast(x) => &x.attrs,
        Expr::Block(x) => &x.attrs,
        _ => &[],
    }
}

const fn binary_operator(op: &BinOp) -> Option<BinaryOp> {
    Some(match op {
        BinOp::Add(_) => BinaryOp::Add,
        BinOp::Sub(_) => BinaryOp::Sub,
        BinOp::Mul(_) => BinaryOp::Mul,
        BinOp::Div(_) => BinaryOp::Div,
        BinOp::Rem(_) => BinaryOp::Rem,
        BinOp::And(_) => BinaryOp::And,
        BinOp::Or(_) => BinaryOp::Or,
        BinOp::BitXor(_) => BinaryOp::BitXor,
        BinOp::BitAnd(_) => BinaryOp::BitAnd,
        BinOp::BitOr(_) => BinaryOp::BitOr,
        BinOp::Shl(_) => BinaryOp::Shl,
        BinOp::Shr(_) => BinaryOp::Shr,
        BinOp::Eq(_) => BinaryOp::Eq,
        BinOp::Lt(_) => BinaryOp::Lt,
        BinOp::Le(_) => BinaryOp::Le,
        BinOp::Ne(_) => BinaryOp::Ne,
        BinOp::Ge(_) => BinaryOp::Ge,
        BinOp::Gt(_) => BinaryOp::Gt,
        _ => return None,
    })
}
