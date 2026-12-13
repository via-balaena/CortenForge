# CortenForge Infrastructure Specification

> **Purpose**: Define the immutable constraints that enable unlimited freedom within.
> Like parametric constraints in CAD, these rules let teams scale without chaos.

> **Target**: Industrial-scale reliability. ISO 26262 / IEC 62304 / DO-178C awareness.
> Enterprise-grade foundation for mechatronics, simulation, and physical systems.

---

## Philosophy

```
Constraints enable freedom.
Automation prevents human error.
Provenance enables trust.
Traceability enables certification.
```

---

## The Four Pillars

### 1. Quality Gates (IMPLEMENTED)
Every line of code meets A-grade standard before merging.

### 2. Supply Chain Security (IMPLEMENTED)
Every dependency is audited, every artifact has provenance.

### 3. Traceability (PLANNED)
Every test links to a requirement, every requirement to a risk.

### 4. Automation (CONTINUOUS)
Humans review; machines enforce.

---

## Current State

### Implemented (A-Grade)

| System | Tool | Enforcement |
|--------|------|-------------|
| Formatting | rustfmt | CI blocks on diff |
| Linting | clippy pedantic+nursery | CI blocks on warning |
| Testing | cargo test | CI blocks on failure |
| Coverage | `cargo xtask grade` (llvm-cov) | ⚠ **Measured weekly, not per-PR.** `grade-all` still runs `--skip-coverage` on every PR shard, so coverage does not block a merge. `scheduled.yml`'s `coverage` job runs the same grader WITHOUT that flag, sharded 3 ways — one instrument, per-crate thresholds, reproducible locally by `cargo xtask grade <crate>`. It replaced a `cargo tarpaulin --workspace --fail-under 75` job that was a workspace *aggregate* and had never produced a number (compile failure, red every run since 2026-06-28). Honest tradeoff: a coverage regression is caught within a week of landing, not before. |
| Documentation | rustdoc | CI blocks on warning |
| Safety | clippy unwrap_used/expect_used | CI blocks on lib code violation |
| Dependencies | cargo-deny | CI blocks on advisory/license |
| Bevy-free | cargo tree | CI blocks Layer 0 violations |

### Enhancement Roadmap

```
TIER 1: Non-Negotiable Foundation        [COMPLETE]
├── cargo-audit (CVE scanning)           [x] In quality-gate.yml
├── SBOM generation (CycloneDX)          [x] In quality-gate.yml
├── Pre-commit hooks                     [x] Source xtask/hooks/, auto-installed
├── Conventional commits                 [x] Enforced by commit-msg hook
├── Signed commits/releases              [ ] Branch protection (manual)
└── cargo-semver-checks                  [x] In quality-gate.yml

TIER 2: Scale Enablers                   [PARTIAL]
├── Multi-arch CI (ARM64, WASM)          [x] In quality-gate.yml
├── Benchmark regression gates           [ ]
├── Mutation testing                     [x] In scheduled.yml (weekly)
├── API stability tracking               [x] Via cargo-semver-checks
└── Traceability infrastructure          [ ] (requirements/ removed — rebuild when needed)

TIER 3: Safety-Critical Ready            [FUTURE]
├── MC/DC coverage tooling               [ ]
├── Formal verification (Kani/Prusti)    [ ]
├── Tool qualification documentation     [ ]
└── Ferrocene certified compiler         [ ]
```

---

## Tier 1: Non-Negotiable Foundation

These constraints MUST be in place before scaling the team.

### 1.1 Security Scanning

**Tool**: `cargo-audit`
**Frequency**: Every CI run
**Policy**: Block on any RUSTSEC advisory

```yaml
# .github/workflows/quality-gate.yml addition
security:
  runs-on: ubuntu-latest
  steps:
    - uses: actions/checkout@v4
    - uses: rustsec/audit-check@v1
      with:
        token: ${{ secrets.GITHUB_TOKEN }}
```

**Why**: Known vulnerabilities in dependencies are the #1 attack vector.
CVE-2024 data shows 70% of breaches involve known, patchable vulnerabilities.

### 1.2 SBOM Generation

**Tool**: `cargo-cyclonedx`
**Format**: CycloneDX 1.5 (OWASP standard)
**Output**: one `<crate>.cdx.json` per workspace member; the release attaches
`cf-studio-gui.cdx.json` (see `release.yml` — there is no `--output-file` flag).

```bash
cargo install cargo-cyclonedx
cargo cyclonedx --format json
```

**Why**:
- US Executive Order 14028 mandates SBOMs for federal software
- EU Cyber Resilience Act requires SBOMs for all software
- Enables downstream vulnerability scanning

### 1.3 Pre-Commit Hooks

**Source of truth**: `xtask/hooks/pre-commit` and `xtask/hooks/commit-msg` — the
hook scripts themselves, tracked and pinned to LF in `.gitattributes`. ⚠ To change
what a hook DOES, edit those files. Do not add hook text to `xtask/build.rs`: it
holds an `include_str!` of them, and a second copy of the text is exactly the drift
that left the scan/mesh guard uninstalled on most checkouts (#833).

**Installers**: two, both reading the same source and pairing each text with its
filename through the single `hook_install::HOOKS` table —
- `xtask/build.rs` — automatic on first `cargo build` of any xtask command. Replaces
  a hook that is ours and out of date, repairs a missing executable bit, and leaves a
  foreign hook alone. Every outcome except "already ours and current" is announced
  with a `cargo:warning`, because a guard that is not armed must never be silent.
  Two silences are deliberate: it does nothing under `CI`/`GITHUB_ACTIONS`, and it
  stays quiet when there is no `.git` at all (a vendored copy, a tarball). ⚠ The
  first bites locally if you export `CI=1` in your own shell — the build then
  installs nothing and says nothing. `cargo xtask setup` deliberately does NOT
  honour those variables, so it is the way out of that state.
- `cargo xtask setup` — the one-command heal, and `cargo xtask uninstall` its
  inverse. Both make the SAME ownership check `build.rs` makes: a hook that is not
  ours is neither overwritten nor deleted, and they say so. They treat an up-to-date
  hook exactly as `build.rs` does: its executable bit is repaired IN PLACE (`chmod`),
  never rewritten. (⚠ Not "identical in every way" — they differ deliberately three
  times: `setup` ignores `CI`/`GITHUB_ACTIONS`, as the bullet above says; it BAILS
  where `build.rs` warns and carries on; and **`uninstall` will clean a hooks
  directory git cannot exec from, which both installers refuse to write to** — see
  below. That last one is the way out for a checkout whose every commit is being
  refused by a hook we installed, so it is worth knowing before you need it.)
  ⚠ Rewriting looked equivalent and was not —
  the atomic write renames over the path, so it replaced a symlinked hook with a
  regular file, and rewrote the file (new inode) on every single run. ⚠ It does NOT
  stop a tracked hook at 644 becoming 755 — that still happens, and must, because git
  ignores a hook without the executable bit.

  ⚠ This used to be the opposite: `setup` wrote both hooks unconditionally and
  `uninstall` deleted by filename, so the two installers reached opposite verdicts on
  the same file and the untested one destroyed data. Resolving the hooks directory
  properly is what forced the fix — run from a linked worktree, these commands reach
  the MAIN checkout's shared hooks, so the clobber was no longer confined to whoever
  typed the command.

Both resolve the directory by ASKING git (`rev-parse --show-toplevel
--git-common-dir --git-path hooks --git-path hooks/pre-commit`; the fourth question is
explained under "Some `core.hooksPath` spellings name a directory git will not run OUR
file from" below) rather than joining `.git/hooks` onto the repo
root — that join is silently wrong under `core.hooksPath`, in a linked worktree
(whose `.git` is a *file*, so the path does not exist), and with
`--separate-git-dir`. In each case the old code wrote a file git never reads, and
reported success.

Asking git costs a property the naive join had for free: the join could never leave
the checkout. Three checks restore it — git's `--show-toplevel` must be the directory
we asked about (git finds a repo by walking UP, so a vendored copy resolves to the
ANCESTOR repo); the hooks directory must lie inside the common git dir or the working
tree; and `GIT_DIR`/`GIT_WORK_TREE` are cleared before asking, because with `GIT_DIR`
set git skips discovery and answers the toplevel question with our own path while
answering the others for a different repository.

If git cannot be asked at all, resolution falls back to `<root>/.git/hooks` when that
`.git` is a real directory — installing nothing would be a regression for a container
with no `git` binary or a repo tripping `dubious ownership`. ⚠ The fallback is the
LAST resort, not the second: git's own answer always wins when there is one. The one
case the fallback cannot see is a `core.hooksPath` on a machine where git cannot run
at all — nothing can, and it is the only remaining way to be told "Installed" about a
file git does not read.

The ask deliberately passes NO `--path-format=absolute`. Asking for it made git's
answer easier and the code harder: a git older than 2.31 (Ubuntu 20.04 ships 2.25)
does not know the flag, echoes it, and exits 0 — which forced a second ask, a second
parser, an absolute-path rule to tell the two apart, and a documented order between
their answers. Every option now passed shipped in git 2.5 (2015) or earlier.

⚠ The price is that resolving `..` and symlinks is now OUR job on every machine,
where git's own `--path-format=absolute` used to do it whenever it could. Review
found two containment escapes in that walk which the two-ask design never reached,
precisely because on a modern git it never ran. Both are fixed and gated, and the
tests use git's own answer as the oracle — but the walk should be read as
load-bearing for everyone, not as a legacy path.

⚠ Because `GIT_DIR`/`GIT_WORK_TREE` are cleared, a working tree checked out purely
through those variables (a bare repo plus `GIT_WORK_TREE`) can no longer be resolved.
That trade is deliberate — with both set, git still answers the ownership question
with our own directory while answering the rest for the other repository — and the
build says so by name rather than falling silent.

⚠⚠ **ONE WAY TO DISARM THE GUARD SILENTLY, AND IT IS CARGO'S, NOT OURS.** Clearing a
hook's executable bit (`chmod -x`) leaves its **mtime unchanged** — measured — and
cargo's `rerun-if-changed` freshness check compares mtimes. So the build script does
not re-run, the hook stays unarmed through any number of `cargo build`s, and a staged
`.stl` commits successfully. Worse, cargo REPLAYS the previous run's `cargo:warning=`
lines on a no-op build, so you may see "Repaired the pre-commit hook's executable bit"
while nothing was repaired.

Three things bound it, none of them ours: **`cargo xtask setup` always runs and
repairs any ordinary hook file** — that is the remedy (⚠ except a hook that is a
SYMLINK with a non-executable target, where `chmod` would follow the link onto a
different file; it names the resolved target for you to chmod and exits non-zero);
DELETING a hook does re-trigger the build script; and
git prints `hint: the '…/pre-commit' hook was ignored because it's not set as
executable`, which can be switched off. ⇒ **If you ever chmod a hook, run
`cargo xtask setup`.** Nothing else will notice.

⚠ **A `core.hooksPath` pointing through a BROKEN symlink installs where git cannot
follow.** With a symlink cycle and `core.hooksPath = a/../hooks`, the `..` pops the
unresolved link and resolution answers `<repo>/hooks` — which exists, so the hooks are
written and reported installed — while git cannot traverse the cycle at all (`fatal:
More than 32 nested symlinks`) and runs nothing. An EMPTY symlink target (macOS
permits `ln -s ""`) is worse: git and the installer agree on the directory, but the
kernel refuses to traverse `empty/`, so the hook does not run and **the commit is not
blocked** — demonstrated end to end. Both require a `core.hooksPath` git itself cannot
use; detecting them would mean re-implementing the kernel's path traversal, which is
the class of reimplementation this arc has already paid for twice.

⚠ **The same family, reached through a MISSING directory rather than a broken link:**
`core.hooksPath = nope/../gh`, where `nope` does not exist. Resolution pops the `..`
lexically and answers `<repo>/gh`; the kernel does not, so git can never open the
path. We install into `<repo>/gh` and report success while the hook never runs.
Accepted for the same reason as the others — the alternative is re-implementing
traversal — and named here so it is met as a decision.

⚠ **Some `core.hooksPath` spellings name a directory git will not run OUR file from,
and those are REFUSED rather than installed into.** git execs `<hooksPath>/<name>`
directly — no shell — so the answer is the front of a command line, and three ways of
spelling a perfectly good directory stop that command from being our hook:

- **`.` or `./`** — git's own path cleanup strips the leading `./`, leaving the bare
  word `pre-commit`; `execvp` searches `PATH` and the commit dies with `error: cannot
  run pre-commit: No such file or directory`.
- **anything beginning with `-` or `+`** (`core.hooksPath = -hooks`) — `execve`
  succeeds into the kernel's shebang handler, which hands the script path to the
  interpreter as its first argument, and `/bin/sh` parses it as an OPTION STRING
  (`/bin/sh: -/: invalid option`). POSIX shells take `+` the same way.
- **an empty value**, which a script setting `core.hooksPath` from an unset variable
  produces — git answers `./` for the directory but execs `/pre-commit` at the
  FILESYSTEM root, so commits succeed and the hook is never read.

Measured on git 2.50.1 across 20 spellings, each installed-and-committed — ⚠ read
that sweep as MOTIVATION, not evidence: it is not in the tree, and what runs on every
`cargo test` runs is the nine-shape live gate in `hook_install.rs`. The first
two brick the checkout, the third is a silent false success. Installing therefore
either breaks a working repository — with an error naming neither CortenForge nor
`core.hooksPath` — or reports a guard that is not armed. Both installers decline and
say which setting to change. This is the one refusal that is not about ownership: the
directory *is* ours to write.

⚠ **`cargo xtask uninstall` is the way out**, and it is the only command that will act
on such a directory. A checkout stranded like this got that way by having our hooks
installed there before the refusal existed — so every commit is being refused by a
hook we put down, and telling that developer to fix their config and re-run the
installer would be answering an uninstall with install advice. Both installers still
refuse to WRITE; only removal is allowed, and only after containment has passed.

⚠ **The directory answer cannot decide this, so we ask git for the path it execs.**
`core.hooksPath = .` and `= ./.` both make `rev-parse --git-path hooks` answer `.`,
and git refuses the commit under one and runs the hook under the other — git's cleanup
strips one `./` from the directory answer and from the exec path independently, so the
directory answer is a cleanup behind the string git runs. The ask therefore carries a
fourth question, `--git-path hooks/pre-commit`, and the rule reads THAT.

Relative answers — which is what git USUALLY returns for the git dir and the hooks
path, though a linked worktree and an absolute `core.hooksPath` both answer
absolutely — are NORMALISED, not merely joined: `..` and symlinks
are resolved the way git resolves them. Without that, `core.hooksPath =
../shared-hooks` produced `<repo>/../shared-hooks`, which `starts_with` accepts
component-wise — containment defeated.

**Checks**:
- **Scan/mesh guard** — refuses 23 staged mesh, point-cloud and medical
  extensions (see 1.3.1 below for the list and the policy). Runs first: it is a
  safety rule, not a quality one.
- Format check (`cargo fmt --check`) on the crates with staged changes, the same
  set clippy checks. When formatter configuration is staged (`rustfmt.toml`,
  `rust-toolchain.toml`), it checks every workspace crate instead, since that
  configuration reformats them all. The crates go to cargo in one call; only if
  the OS refuses the command line as too long is the list halved and each half
  tried. The whole workspace comes to about 63 000 characters of paths, and
  Windows allows 32 767 (os error 206). CI's format job checks the whole workspace.
- ⚠ A Windows checkout made before `.gitattributes` pinned `*.rs` to LF keeps its
  CRLF files, because pulling the attribute does not rewrite unchanged files. The
  format check then reports "Incorrect newline style". `cargo fmt -p <crate>`
  rewrites them as LF, which git sees as no change.
- Clippy check — **`--all-targets`** (lib, bins, tests, benches, examples) on the
  crates with staged changes, `-D warnings`
- Commit message validation (conventional commits). `Merge`/`Revert` subjects and
  the `fixup!`/`squash!`/`amend!` autosquash markers are allowed — rejecting those
  forced `--no-verify`, which drops the scan/mesh guard too.

```bash
# Hooks are auto-installed when building xtask, into the directory git reports.
# The hooks run, each scoped to the crates owning the staged files (not the workspace),
# the format check over every crate if formatter configuration is staged:
cargo fmt -p <changed> -- --check || exit 1
cargo clippy -p <changed> --all-targets --all-features -- -D warnings || exit 1
```

⚠ A staged file that belongs to no crate lints nothing. The walk now examines every
directory up to and INCLUDING the repository root, so a repo whose root is a crate has
that crate linted — it used to stop one level short, and the message blamed a "virtual
manifest", which was the wrong cause: a root manifest *with* a `[package]` behaved
identically. For CortenForge the root manifest genuinely is a virtual workspace, so a
root-only `Cargo.toml` change (including `[workspace.lints]`) still lints nothing.
That is a real gap: linting the whole workspace is what pre-commit speed rules out.

**Why**: Shift left. Catch issues before they hit CI.
Saves developer time (fast local feedback) and CI resources.

#### 1.3.1 No scan or mesh binaries in this repository — hard rule

**This repository is PUBLIC, and some of the casting pipeline's inputs are
anatomical scans of a real person — or will be.** Today's fixtures are physical
STAND-INS (a clay form); the rule holds regardless, because the real scans are
the point of the capstone and one miss is unrecoverable. They must never be
committed here.

Where the data lives instead: `~/scans/`, reached by `CF_CAST_ITER1_DIR` (see
`design/cf-cast/tests/iter1_gate.rs`, which is `#[ignore]`d precisely so the standard
suite needs no out-of-repo fixture) or regenerated by `cf-cast`. Nothing in this repo
has ever tracked a mesh or a scan. Re-verified 2026-08-31 across **all 23**
guarded extensions — zero tracked, and zero ever added in history:

```sh
EXTS=$(grep -o "icase)\*\.[a-z0-9]*" xtask/hooks/pre-commit \
       | sed 's/icase)//' | sed "s/^/':(icase)/;s/\$/'/" | tr '\n' ' ')
eval "git ls-files -- $EXTS"                                        # index
eval "git log --all --diff-filter=A --name-only --pretty=format: -- $EXTS"
```

⚠ The command builds its pathspecs FROM the hook rather than repeating them, so
it cannot check a stale list — the mistake the previous version of this note
made, having been written when the guard covered seven.

That was **habit, not a rule**, until 2026-07-29: `git add` was observed accepting a
29 MB anatomical scan without complaint. A pushed blob is in the public history
permanently and cannot be meaningfully recalled. So it is enforced in two layers,
because the cost of a single miss is unrecoverable:

| layer | catches | cannot catch |
|---|---|---|
| `.gitignore` blanket (23 extensions, same set as layer 2) | `git add`, `git add .` | `git add -f`; and an UPPERCASE `PART.STL` wherever `core.ignorecase=false` (Linux, CI) — these patterns are case-sensitive, unlike layer 2's |
| pre-commit guard (`xtask/hooks/pre-commit`) | `git add -f`, anything already staged, any case (`:(icase)`) | a commit made with `--no-verify`; with `CF_ALLOW_MESH=1` **already exported**, a commit made while git cannot read the index (see below); and **any extension not in the list** |

⚠ **Both layers are ALLOWLISTS, and that is still the largest hole** — but the
policy behind the list CHANGED on 2026-08-31, when the pipeline was first pointed
at a full-resolution body-shaped scan and its sensitivity was raised. That fixture
turned out to be a physical stand-in — which is the right time to widen a guard,
not after the real data lands.

**Old policy: the guard tracked the formats `mesh-io` reads and writes**, and so
it lagged them. `.step`/`.stp` were in neither layer until 2026-08-27 despite
`MeshFormat::Step` existing all along. Under that policy a scan exported as
`.glb`, `.gltf`, `.off`, `.pcd`, `.e57` or `.fbx` passed both layers untouched.

**New policy: the guard tracks what a SCANNER OR MEDICAL SOURCE CAN EMIT**, which
is a superset of what we can read. It now covers 23 extensions — the 7 mesh
formats plus point clouds (`.e57` `.pcd` `.pts` `.ptx` `.las` `.laz`), medical
(`.dcm` `.nii`) and interchange (`.glb` `.gltf` `.fbx` `.dae` `.off` `.amf`
`.3ds` `.wrl`). Six of the seven formats the old note named as walking straight
through are now blocked.

⇒ **The rule that replaces "when `mesh-io` learns a format":** both layers and
their tests must learn a format when **any device we might point at a body can
export it**, whether or not this codebase can open it. The tests derive their
list from the hook's own pathspec (`guarded_extensions()` in
`xtask/src/setup.rs`), so extending the guard extends its coverage automatically.

⚠ **`.xyz` remains deliberately uncovered.** It is a point-cloud extension, but
it is also the default for ordinary numeric data, and `.gitignore` would swallow
those silently. A guard that trains people to reach for `git add -f` is worse
than the gap it leaves. **This is the known, accepted hole** — plus, as always,
any extension nobody has thought of.

Neither layer can untrack anything: zero meshes are tracked, and `.gitignore` never
applies to files already in the index. The `sim/L0/tests/assets/mujoco_menagerie`
assets are a **submodule** — its contents belong to its own repository and are
unaffected.

⚠ `CF_ALLOW_MESH=1` has a second effect, added deliberately and worth knowing. If
git cannot read the staged file list at all, the guard cannot run; without the
override the hook REFUSES the commit, and with it the guard is skipped entirely and
says so. That is the lesser evil — the alternative is `git commit --no-verify`, which
disables the commit-message hook as well — but it means someone who exports
`CF_ALLOW_MESH=1` permanently has turned the guard into best-effort. Set it per
command, not in your shell profile.

Escape hatch, for a genuinely non-personal fixture mesh:

```bash
CF_ALLOW_MESH=1 git commit ...
```

Use it deliberately and never for anything derived from a person.

### 1.4 Safety Lint Policy

**Principle**: Library code must never panic on recoverable errors or silently discard Results.

**Implementation** (two-tier approach):
1. **Workspace level** (Cargo.toml):
   - `unwrap_used = "warn"`, `expect_used = "warn"` (tests can use)
   - `let_underscore_must_use = "deny"` (prevent silent failures)
2. **Crate level** (lib.rs): `#![cfg_attr(not(test), deny(clippy::unwrap_used, clippy::expect_used))]`

**Effect**:
- **Library code**: `unwrap()` and `expect()` are **denied** (compile error)
- **Test code**: `unwrap()` and `expect()` are **warned** (allowed, follows ecosystem norms)
- **Doc examples**: Allowed (clippy doesn't check doc examples for these lints)
- **Discarded Results**: `let _ = result` is **denied** everywhere (prevents silent failures)

```rust
// In every lib.rs:
// Safety: Deny unwrap/expect in library code. Tests may use them (workspace warns).
#![cfg_attr(not(test), deny(clippy::unwrap_used, clippy::expect_used))]
```

**Silent failure prevention**:
```rust
// This is DENIED - silent failure
let _ = file.write_all(data);

// Must either handle the error or explicitly allow with justification
#[allow(clippy::let_underscore_must_use)] // String::write_fmt is infallible
let _ = write!(string, "...");
```

**Rationale** (the "Siemens/Caltech" approach):
- Library `unwrap()` → production crash → **catastrophic**
- Test `unwrap()` → test failure obscured → **annoying, not catastrophic**
- Discarded Result → silent data loss → **insidious bugs**
- The entire Rust ecosystem uses `unwrap()` in tests; fighting this creates friction
- Explicit policy is better than silent configuration

**Why not stricter?**
- Requiring `#[allow]` on every test would add 200+ annotations
- Tests are not production code - they're quality infrastructure
- Community norms matter for contributor onboarding

### 1.5 Conventional Commits

**Format**: `<type>(<scope>): <description>`
**Types**: feat, fix, refactor, test, docs, chore, perf, ci
**Enforcement**: commit-msg hook (auto-installed)

```
feat(mesh-repair): add hole-filling edge case detection
fix(mesh-io): handle malformed STL headers gracefully
refactor(mesh-sdf): extract grid interpolation into separate module
```

**Why**:
- Enables automatic changelog generation
- Semantic versioning from commit history
- Clear communication of change intent

### 1.6 Signed Commits

**Requirement**: All commits to main/develop must be signed
**Methods**: GPG key or SSH key signing
**Verification**: GitHub verified badge

```bash
# Developer setup
git config --global commit.gpgsign true
git config --global user.signingkey <KEY_ID>
```

**Branch Protection Rule**:
```
Require signed commits: ✓
```

**Why**:
- Proves commit authorship (non-repudiation)
- Required for supply chain security (SLSA Level 2+)
- Defense against commit spoofing attacks

### 1.7 Semantic Versioning Enforcement

**Tool**: `cargo-semver-checks`
**Policy**: Block PRs that introduce breaking changes without major version bump

```yaml
semver:
  runs-on: ubuntu-latest
  steps:
    - uses: actions/checkout@v4
      with:
        fetch-depth: 0
    - name: Check semver
      uses: obi1kenobi/cargo-semver-checks-action@v2
```

**Why**:
- Downstream crates depend on stable APIs
- Breaking changes must be intentional and documented
- Enables confident dependency updates

---

## Tier 2: Scale Enablers

These constraints enable team growth and cross-platform reliability.

### 2.1 Multi-Architecture CI (IMPLEMENTED)

**Targets**:
| Target | OS | Arch | Status |
|--------|-----|------|--------|
| x86_64-unknown-linux-gnu | Linux | x64 | ✓ most jobs + build-check (tag, release) |
| x86_64-apple-darwin | macOS | x64 | **-** (see note) |
| x86_64-pc-windows-msvc | Windows | x64 | ✓ cross-os (PR, debug) + build-check (tag, release) |
| aarch64-apple-darwin | macOS | ARM64 | ✓ cross-os (PR, debug) + conformance-macos (PR, release) + build-check (tag, release) |
| aarch64-unknown-linux-gnu | Linux | ARM64 | - |
| wasm32-unknown-unknown | WASM | - | ✓* grade, criterion 7 (L0 only) |

⚠ `x86_64-apple-darwin` has had no builder since 2026-09-02, and never had CI
coverage: its only builder was the Cendrillon release matrix's cross-compile
leg, which was `beta: true` (a failed Intel build shipped anyway) and ran on tag
pushes only. ⚠ The release notes now tell every platform to build from source,
Intel macOS included, so that target is the one where the instructions are
wholly unverified — previously its `beta: true` leg at least went red.
⚠ The wasm ✓* FAILS OPEN: `rust-toolchain.toml` records that when
the target is not installed, criterion 7 degrades to `Manual` and
`overall_automated` SKIPS `Manual`, so the tick can appear with nothing checked.
The arm64-macOS and wasm rows named jobs that were since deleted
(`test-arm64` by #138 as redundant, `wasm` when grade's criterion 7 became the
single source of truth); both now name what actually runs.

**Why**:
- Apple Silicon is now majority Mac market
- ARM servers (AWS Graviton, Azure Ampere) are cost-effective
- WASM enables browser deployment (CortenForge Studio vision)

### 2.2 Benchmark Regression Detection

**Tool**: Criterion + `critcmp` or GitHub Action
**Policy**: Warn on >5% regression, block on >20%
**Storage**: Benchmark results in separate branch or artifact

```yaml
benchmarks:
  runs-on: ubuntu-latest
  steps:
    - uses: actions/checkout@v4
    - name: Run benchmarks
      run: cargo bench --all-features -- --save-baseline pr
    - name: Compare to main
      run: |
        git fetch origin main
        cargo bench --all-features -- --baseline main --compare
```

**Why**:
- Performance is a feature for real-time systems
- Regressions are often invisible without measurement
- Catches accidental algorithmic complexity increases

### 2.3 Mutation Testing

**Tool**: `cargo-mutants`
**Frequency**: Weekly or on-demand (expensive)
**Target**: <30% mutation survival rate

```bash
cargo install cargo-mutants
cargo mutants --package cortenforge-mesh-repair -- --release
```

**Why**:
- Coverage ≠ test quality
- Mutation testing proves tests actually catch bugs
- "If I break this code, will a test fail?"

### 2.4 Traceability Infrastructure

**Status**: The `requirements/` directory was removed (single file, no code consumers).
Traceability infrastructure will be rebuilt when the project scales to need it.

**Why**:
- ISO 26262 / IEC 62304 / DO-178C all require bidirectional traceability
- Enables impact analysis ("what tests cover this requirement?")
- Proves completeness ("are all requirements tested?")

---

## Tier 3: Safety-Critical Ready

These prepare for formal certification (ASIL D, Class C, DAL A).

### 3.1 MC/DC Coverage

**Requirement**: Modified Condition/Decision Coverage
**Tool**: LLVM coverage with MC/DC support (experimental) or commercial tools
**When**: Targeting automotive (ISO 26262 ASIL D) or aerospace (DO-178C Level A)

**What it means**:
```rust
if a && b {  // Need tests where:
    // ...   // 1. a=true, b=true (decision true)
}            // 2. a=false, b=true (a independently affects decision)
             // 3. a=true, b=false (b independently affects decision)
```

### 3.2 Formal Verification

**Tools**:
- **Kani**: Model checker for Rust (Amazon-developed)
- **Prusti**: Verification framework (ETH Zurich)

**Targets**: Critical algorithms only
- mesh-repair topology operations
- sim-core critical algorithms

**Why**: Proves absence of bugs, not just presence of tests.

### 3.3 Certified Compiler

**Tool**: Ferrocene (ISO 26262 / IEC 61508 qualified)
**When**: Deploying to safety-critical hardware
**Cost**: Commercial license required

---

## Enforcement Summary

### Pre-Commit (Local)
```
┌─────────────────────────────────────────┐
│ Developer Machine                        │
├─────────────────────────────────────────┤
│ git commit                               │
│   ├── pre-commit hook (auto-installed)   │
│   │   ├── cargo fmt --check              │
│   │   └── cargo clippy -D warnings       │
│   └── commit-msg hook (auto-installed)   │
│       └── conventional commit format     │
└─────────────────────────────────────────┘
```

### CI Pipeline (Remote)
```
┌─────────────────────────────────────────┐
│ GitHub Actions                           │
├─────────────────────────────────────────┤
│ Push / PR                                │
│   ├── format (rustfmt)                   │
│   ├── lint (clippy)                      │
│   ├── test (3 platforms)                 │
│   ├── (NO coverage — --skip-coverage;    │
│   │    measured weekly, see below)       │
│   ├── docs (rustdoc)                     │
│   ├── safety (clippy unwrap_used deny)   │
│   ├── security (cargo-audit)             │
│   ├── dependencies (cargo-deny)          │
│   ├── bevy-free (Layer 0 check)          │
│   ├── semver (cargo-semver-checks)       │
│   ├── sbom (cargo-cyclonedx)             │
│   ├── cross-os (macOS + Windows)         │
│   ├── conformance-macos (arm64, release) │
│   └── wasm — grade criterion 7, not a job│
│                                          │
│ Merge to main                            │
│   ├── All above pass                     │
│   ├── Signed commit verified             │
│   └── Required reviewers approved        │
│                                          │
│ Release tag                              │
│   ├── build-check (3 triples, blocking)  │
│   ├── sbom — only asset, if produced     │
│   ├── Changelog generated                │
│   └── crates.io publish (publish.yml)    │
└─────────────────────────────────────────┘
```

### Periodic Jobs
```
┌─────────────────────────────────────────┐
│ Scheduled                                │
├─────────────────────────────────────────┤
│ Weekly                                   │
│   ├── cargo-audit (fresh advisories)     │
│   ├── xtask grade-all (per-crate         │
│   │    COVERAGE — 3 shards, no           │
│   │    --skip-coverage)                  │
│   ├── cargo-mutants (mutation testing)   │
│   └── dependency-review (updates)        │
│                                          │
│ Monthly                                  │
│   └── benchmark regression vs baseline   │
└─────────────────────────────────────────┘
```

---

## Metrics Dashboard

Track these metrics for health visibility:

| Metric | Target | Current | Trend |
|--------|--------|---------|-------|
| Test Coverage | ≥75% **per crate** | see weekly `Coverage` job | → |
| Clippy Warnings | 0 | 0 | → |
| Doc Warnings | 0 | 0 | → |
| Security Advisories | 0 | ? | - |
| Mutation Survival | <30% | ? | - |
| A-Grade Crates | 20 | 20 | → |
| Build Time (clean) | <10min | ? | - |
| Build Time (cached) | <2min | ? | - |

---

## Implementation Priority

### Completed
- [x] `cargo-audit` in CI
- [x] SBOM generation in CI
- [x] `cargo-semver-checks` in CI
- [x] ARM64 CI target (macOS)
- [x] WASM CI target (Layer 0 crates)
- [x] Mutation testing (weekly scheduled)
- [ ] Traceability infrastructure (requirements/ removed — rebuild when needed)
- [x] Pre-commit hooks (source xtask/hooks/, auto-installed)
- [x] Conventional commit enforcement (commit-msg hook)

### Remaining (As Needed)
- [ ] Signed commits (GitHub branch protection)
- [ ] Benchmark regression detection
- [ ] Linux ARM64 CI target
- [ ] Formal verification for critical paths
- [ ] Ferrocene evaluation for safety-critical

---

## References

- [SLSA Framework](https://slsa.dev/) - Supply chain security levels
- [OpenSSF Scorecard](https://securityscorecards.dev/) - Security health metrics
- [Ferrocene](https://ferrocene.dev/) - Safety-certified Rust compiler
- [ISO 26262](https://www.iso.org/standard/68383.html) - Automotive functional safety
- [IEC 62304](https://www.iso.org/standard/38421.html) - Medical device software
- [DO-178C](https://www.rtca.org/) - Aerospace software certification

---

*Last updated: 2026-03-19*
*Version: 1.4.0 - Post-cleanup: 20 library crates (10 mesh + 3 design + 7 sim)*
