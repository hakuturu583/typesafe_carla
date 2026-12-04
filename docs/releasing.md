# Releasing to PyPI

typesafe_carla publishes three distributions:

| Distribution | Contents | Version | Built by |
|---|---|---|---|
| `typesafe-carla` | Codon sources, `libtypesafe_carla_ffi.so` (LibCarla linked in statically) for each CARLA ref of `tools/release_carla_refs.txt`, the `typesafe-codon` launcher, the prebuilt `typesafe_carla.carla` CPython package (`typesafe_carla/carla/_prebuilt`) | `python/typesafe_carla/__init__.py` | scikit-build-core (+ cibuildwheel, manylinux_2_28), once per CARLA ref; `tools/merge_native_wheels.py` (release job `wheel-merge`); then `tools/add_pycarla_to_wheel.py` (release job `wheel-pycarla`) |
| `typesafe-carla-toolchain` | The pinned Codon compiler | `toolchain/pyproject.toml` (= Codon version, `.postN` for repackaging) | hatchling + `toolchain/hatch_build.py` |
| `mini-carla` | The CARLA-compatible simulator (`simulator/`): the `mini-carla` Rust executable and the `mini_carla` Python launcher | `typesafe-carla`'s (`simulator/Cargo.toml`) | maturin (release job `mini-carla`, manylinux_2_28), published by `publish-mini-carla` after `typesafe-carla` |

`mini-carla` has the same version as `typesafe-carla`: `tools/bump_version.py`
sets `simulator/Cargo.toml` (which the wheel's version comes from), its
`Cargo.lock` entry and the launcher's `__version__` together with the two
files above, the release job commits them with the bump, the tag check covers
`simulator/Cargo.toml`, and the `mini-carla` job checks the built wheel's
version, runs the executable and starts a simulator from the launcher.

All are built for Linux x86_64 and aarch64, each natively on its own runner
(`ubuntu-24.04` / `ubuntu-24.04-arm`; the `wheel`, `wheel-pycarla` and
`toolchain` jobs are a matrix over the two, their artifacts suffixed
`-x86_64` / `-aarch64`). `typesafe-carla` is tagged
`py3-none-manylinux_*`, so one wheel serves every Python 3 version. Its one
CPython extension, the prebuilt `typesafe_carla/carla/_prebuilt/_carla.so`,
does not change that: Codon compiles it without Python headers, the same
bytes for every Python version, and it finds the native library and the Codon
runtime at run time. The `wheel-pycarla` job compiles it (15-50 min, ~14 GB,
more on aarch64) in the manylinux image from the built wheel and the toolchain
wheel, adds it, and imports the result under another Python with building
disabled; the publish jobs upload those wheels (`dist-wheel-pycarla-*`). A prebuilt package
is used only with the toolchain release it was compiled with
(`carla_build.prebuilt_stamp()`, recorded beside it in `_prebuilt/toolchain`)
and unmodified installed sources; otherwise the first import says which of the
two differs (`carla_build.explain_prebuilt_mismatch()`, against the wheel's
RECORD) and builds one into the cache shared by every installation with the
same sources and Codon.

## CARLA refs in a release

A release builds LibCarla from every carla-simulator/carla ref listed in
`tools/release_carla_refs.txt` (of the commit it releases), one per line,
currently `ue5-dev`, `ue58-dev` and `1.0` (the CARLA 1.0 release tag). The wheel of each platform carries a
native library for each:

```
typesafe_carla/_native/libtypesafe_carla_ffi.so              the first ref (the default)
typesafe_carla/_native/BUILD_INFO.json, LICENSE.CARLA, THIRD_PARTY_NOTICES
typesafe_carla/_native/refs/<ref>/libtypesafe_carla_ffi.so    every other ref
typesafe_carla/_native/refs/<ref>/BUILD_INFO.json, ...        (its own notices)
```

`TYPESAFE_CARLA_CARLA_REF=<ref>` selects one at run time
(`typesafe_carla.paths.native_library()`); `typesafe-codon info` lists them.
Only the native library differs between refs: the C ABI, the Codon sources and
the prebuilt `typesafe_carla.carla` (which loads the native library at run
time) are shared, so a second ref adds about 4 MB, not another pycarla build.
A client must match its server's branch, because their RPC messages differ
(`EpisodeSettings` gained a field in `ue58-dev`).

API differences between the refs are absorbed as for 0.10.0: the C ABI and
the Codon API are their union; a LibCarla method one ref lacks is generated
with `optional: {..., missing_in: [<refs>]}` (`TSC_CALL_OPTIONAL`, a
`CarlaError` at run time there), and `tools.bindgen validate` accepts it
missing only on a build of a listed ref.

To add or drop a ref, edit the file (and CI's `libcarla` matrix in
`ci.yml`); the next release builds it. The first ref stays the default for
users who set nothing, so changing it changes what they get.

## Release tags

A release tag is `<version>-<YYYYMMDD>`, which builds every listed ref, or
`<version>-<CARLA ref>-<YYYYMMDD>`, which builds that ref alone:

| Part | Meaning | Example |
|---|---|---|
| `<version>` | the package version, `__version__` in `python/typesafe_carla/__init__.py` (and `codon/typesafe_carla/__init__.codon`) | `0.1.0` |
| `<CARLA ref>` | the carla-simulator/carla branch, tag or commit SHA LibCarla is built from; may contain `-`, `.` and `/`; UE4 refs (`0.9.x`, `ue4-dev`) are rejected | `ue5-dev`, `0.10.0` |
| `<YYYYMMDD>` | the date (UTC, committer date) of the CARLA ref's **last commit** to build (with several refs: of the newest of their last commits) | `20260915` |

So `0.5.0-20261009` means "typesafe_carla 0.5.0 with LibCarla from each
listed ref as of its last commit on or before 2026-10-09" (`ue58-dev` from
that day, `ue5-dev` from its last commit, 2026-09-02),
`0.1.0-ue5-dev-20260915` means "LibCarla from `ue5-dev` alone as of its last
commit on 2026-09-15", and `0.1.0-0.10.0-20250320` pins the `0.10.0` tag. The
workflow resolves each ref to a commit SHA — the latest commit reachable from
the ref with a committer date on or before the end of that day (UTC) — and
builds LibCarla from that SHA, so even a release of moving branches is
reproducible. It fails if a ref does not exist or has no commit by that date,
and logs a warning if no ref has a commit on the tag date.

- **The date must be over.** A hand-cut tag's date must be before today
  (UTC); otherwise commits landing later that day would change what the tag
  resolves to.
- **A SHA ref must name its own commit.** If the ref is a commit SHA (7 to 40
  hex digits), it must resolve to that commit, and the tag date must be that
  commit's date. GitHub would otherwise answer with the SHA's newest ancestor
  on or before the date, and build a different commit.
- **Auto-release tags are not re-checked.** The `release` job tags the ref's
  latest commit with that commit's own date, which may be today. It passes the
  SHA straight to the build instead of resolving the tag again. For any
  release, the SHA in the annotated tag message and in the GitHub release
  notes is authoritative.

To find the date of a ref's last commit, in a CARLA checkout:

```sh
git fetch origin ue5-dev
git log -1 --format=%cd --date=format:%Y%m%d origin/ue5-dev
```

`--date=format:` prints the date in the committer's own time zone; the tag
date is UTC, so near midnight use
`TZ=UTC git log -1 --format=%cd --date=format-local:%Y%m%d origin/ue5-dev`.
`python tools/release_tag.py check <tag>` parses a tag and prints the commits
it resolves to; `python tools/release_tag.py make` forms the tag for the
current package version and the listed refs' latest commits (`make <ref>`:
for that ref alone); `python tools/release_tag.py refs [<ref>...]` resolves
refs (default: the listed ones) to their current commits;
`python tools/release_tag.py unpublished` fails if the package version is
already on PyPI.

The PyPI version is `<version>` alone: the CARLA ref and date are not part of
it. PyPI accepts each version once, so a re-release — a new date or a
different CARLA ref — needs a version bump. The workflow enforces this before
building anything:

- `release` fails if the new version already has a tag (`<version>-*`) or is
  on PyPI;
- `resolve` fails if the version is already on PyPI (TestPyPI for a dry run
  with `publish=true`), except on a re-run (`run_attempt > 1`), which may be
  finishing a partial upload;
- `typesafe-carla` is uploaded without `skip-existing` (except on a re-run),
  so an existing file is an error rather than a silent no-op. Only the
  toolchain upload skips existing files, because its version follows Codon,
  not the release.

What a wheel was built from is
recorded in it: `typesafe_carla/_native/BUILD_INFO.json` and
`typesafe-codon info` show the CARLA ref and commit (of each ref's
library, `_native/refs/<ref>/BUILD_INFO.json`); the annotated tag and the
GitHub release name every ref and SHA.

## One-time setup

1. Create the `typesafe-carla`, `typesafe-carla-toolchain` and `mini-carla`
   projects on PyPI and TestPyPI (a first manual upload, or a "pending
   publisher").
2. For each project on both indexes, add a **Trusted Publisher**:
   - owner/repository: `hakuturu583/typesafe_carla`
   - workflow: `release.yml`
   - environment:

     | | PyPI | TestPyPI |
     |---|---|---|
     | `typesafe-carla` | `pypi` | `testpypi` |
     | `typesafe-carla-toolchain` | `pypi-toolchain` | `testpypi-toolchain` |
     | `mini-carla` | `pypi-mini-carla` | `testpypi-mini-carla` |

   The projects need different environments, and every publisher must
   name one: a publisher with no environment matches both jobs. Trusted
   publishers match on (repository, workflow, environment). With identical
   claims, which project's pending publisher a token exchange reifies is
   arbitrary, and the token is scoped to that one project only, so a run can
   upload one package and fail the other ("400 Non-user identities cannot
   create new projects"). Separate environments make the lookup unambiguous.

   **Migrating from a single environment:** on each index, delete any
   `typesafe-carla-toolchain` publisher (pending or active) registered with
   environment `pypi` / `testpypi` or with no environment, then add it with
   `pypi-toolchain` / `testpypi-toolchain`. PyPI looks up pending publishers
   first, so a stale one would match `publish`'s token exchange and fail it.
   A `typesafe-carla` publisher with `pypi` / `testpypi` is already correct.
3. In the GitHub repository settings, create the environments `pypi`,
   `pypi-toolchain`, `pypi-mini-carla`, `testpypi`, `testpypi-toolchain` and
   `testpypi-mini-carla` **before the first release**: GitHub creates a missing environment on first use, without any
   protection. Protecting `pypi` and `pypi-toolchain` with required reviewers
   is recommended; a release then needs two approvals in sequence (the
   toolchain job, then `typesafe-carla`). If they have
   deployment branch/tag rules, they must allow both `main` (the auto-release
   run is a push to `main`) and, for hand-cut tags, the release tags
   (`[0-9]*.[0-9]*.[0-9]*-*`).
4. Create the labels `release:major`, `release:minor`, `release:patch` and
   `release:none`, and make the `release label` check
   (`.github/workflows/release-label.yml`) required in the branch protection
   of `main`: every PR must then carry exactly one of them before it can be
   merged.
5. The `release` job pushes the version bump to `main` and the tag with
   `GITHUB_TOKEN`: if `main` is protected, allow GitHub Actions to push to it
   (or the release job fails before tagging).
6. The CARLA refs releases build are listed in `tools/release_carla_refs.txt`
   (see "CARLA refs in a release"). The repository variable
   `CARLA_RELEASE_REF` of earlier versions is no longer read.

No API tokens are needed: `release.yml` authenticates through OIDC.

## Choosing the CARLA ref

LibCarla is compiled from CARLA UE5 sources while the wheel is built. The ref
comes from, in order of precedence:

1. `-C cmake.define.TSC_CARLA_GIT_REF=<ref>` (scikit-build config setting)
   or `-DTSC_CARLA_GIT_REF=<ref>` (plain CMake);
2. the `CARLA_GIT_REF` environment variable;
3. the default, `ue5-dev`.

`CARLA_SOURCE_DIR` (or `TSC_CARLA_SOURCE_DIR`) builds from a local checkout
instead of fetching. A ref may be a branch, a tag (e.g. `0.10.0`) or a commit
SHA. UE4 refs (`0.9.x`, `ue4-dev`) are rejected.

The fetched sources get the LibCarla patches in
[`cmake/carla-patches`](../cmake/carla-patches/README.md): fixes upstream does
not have yet (e.g. the Traffic Manager's `InMemoryMap` leak), each proposed
upstream and dropped once every ref we build has it. They are applied with
`git apply` right after the fetch, and configuring fails if one does not
apply, so each must apply to every ref in `tools/release_carla_refs.txt` (and
`0.10.0`, which CI also builds). Their patch id (a hash of the patch files,
`tools/carla_patches.py`; `none` without patches) is part of the fetch's
stamp, so changing the patches fetches and patches the sources again. A
`TSC_CARLA_SOURCE_DIR` tree is the user's and is never patched (patch id
`none`).

`ue5-dev` moves, so every build records what it actually used:

- `typesafe-codon info`, or `carla.libcarla_git_ref()` /
  `carla.libcarla_git_commit()` in Codon;
- `typesafe_carla/_native/BUILD_INFO.json` inside the wheel, which also
  records the LibCarla patch id (`carla_patches`; `typesafe-codon info` shows it).

Releases build each ref from the commit SHA resolved from the release tag (a
dry run, from the current commits of its `carla_refs`) and pass the ref
itself as `TSC_CARLA_REF_NAME`, so a wheel records e.g. ref `ue5-dev` and
commit `1360bb9…`; `tools/check_wheel.py --carla-ref <ref> --carla-commit
<sha>` checks both (with `TYPESAFE_CARLA_CARLA_REF=<ref>` for a ref other than
the default). `tools.bindgen validate` matches `missing_in` against that ref
name.

### LibCarla build cache

Both CI's `libcarla` job and the release `wheel` job cache the LibCarla build
with `actions/cache`, keyed by the resolved CARLA commit SHA:

- CI resolves the ref first (`tools/resolve_carla_ref.sh`, i.e.
  `git ls-remote`; a tag resolves to the commit it tags), builds from that
  SHA, and caches the whole CMake build directory (`build/`: the CARLA sparse
  checkout, the fetched and built dependencies under `_deps/`, LibCarla under
  `carla/`, and the shim) under `libcarla-<os>-<arch>-<runner>-gcc-<version>-
  <toolchain hash>-<CARLA SHA>-<hash of CMakeLists.txt and cmake/>`, one per
  Ubuntu LTS and CARLA ref of the matrix. The toolchain hash
  is of `tools/libcarla_cache_guard.sh --toolchain`: compilers, CMake and
  Ninja. A run on an unchanged commit restores it and only the shim is
  recompiled; a new `ue5-dev` commit misses and builds from scratch. When
  only our CMake files changed, the newest entry of the same SHA and
  toolchain is restored without its `CMakeCache.txt`, so the configure starts
  afresh while make keeps the up-to-date objects. Pull requests restore but
  never save: their entries would be visible to that pull request only and
  push `main`'s out.
- The release `wheel` job keys by the cibuildwheel version (pinned exactly,
  as each release pins its own manylinux image and compiler), the manylinux
  image and architecture, the exact SHA it builds and the hash of `CMakeLists.txt`, `cmake/`
  and `pyproject.toml`
  (`libcarla-wheel-<image>-<arch>-cibuildwheel-<version>-<CARLA SHA>-<hash>`), with
  no fallback key. The cached directory is a host directory bind-mounted into
  the cibuildwheel container at `/libcarla-build` and used as
  scikit-build-core's `build-dir`. Runs on `main` (auto-release, dry runs)
  read and save `main`'s entries; a hand-cut tag's run can read `main`'s
  entries but saves to the tag's own scope, where no later run looks.
- A CMake build directory is not relocatable, so it is always restored to
  the same absolute path. Before configuring, `tools/libcarla_cache_guard.sh`
  compares the CARLA SHA, compilers and CMake recorded in the directory with
  the current ones and empties it on any difference, so a release never
  reuses objects from another CARLA commit or toolchain. A miss is a clean
  build, the same as without the cache.
- CARLA fetches rpclib and recastnavigation from branch archives
  (`archive/refs/heads/<branch>.zip`), not pinned commits, so an entry
  freezes them as they were when it was built; a fresh build of the same
  CARLA SHA may get newer ones.

An entry is about 275 MB compressed (1.1 GB unpacked, mostly Boost sources),
so CI's sixteen legs (four runners times `ue5-dev`, `ue58-dev`, `1.0` and
`0.10.0`) hold about 4.4 GB; a new commit of a moving branch adds four.
GitHub evicts the least recently used entries beyond 10 GB per repository.

The wheel also ships `_native/THIRD_PARTY_NOTICES`, the license notices of
everything LibCarla links statically. They are collected from the fetched
sources at configure time by `cmake/ThirdPartyNotices.cmake`. If a ref links
a new library (directly or transitively), vendors something new in
`LibCarla/source/third-party/`, or drops a license text, configuring fails.
Copyright holders other than CVC in LibCarla's sources are listed
automatically; one in a file that does not say MIT also fails. Add the component's notice there
before releasing that ref.

### LibCarla prebuilt

Local builds can skip compiling LibCarla (minutes) by downloading what CI
built. CI's `libcarla` job publishes, on pushes to `main` and the daily run
(not on pull requests), after its tests pass, one **workflow artifact** per
leg (`actions/cache` entries cannot be downloaded outside a workflow):

    libcarla-prebuilt-<os>-<compiler><major>-<ABI hash>-<CARLA commit SHA>[-p<patch id>]
    e.g. libcarla-prebuilt-ubuntu-22.04-gcc11-e2d542790b19-ada75f920642e18cace0a9f85ecf9d4077ddb531-p7844e61c5231

kept for 14 days (the daily run republishes an unchanged commit, so a
commit CI still builds always has one). The patch id is that of the LibCarla
patches (`cmake/carla-patches`, see [Choosing the CARLA ref](#choosing-the-carla-ref));
without patches there is no suffix, the name prebuilts had before there were
any. So an unpatched prebuilt of the same commit is never picked by a build
that patches, nor the reverse. The name is formed by
`tools/fetch_libcarla_prebuilt.py --print-name <ref>`, both by CI and by the
downloader; CI checks that its ABI hash and patch id are the manifest's.

**Contents.** The build tree is not relocatable, so `cmake --build <dir>
--target libcarla_prebuilt` (defined by source builds,
`cmake/LibCarlaPrebuilt.cmake`) assembles an install prefix instead of
installing CARLA's own rules:

- `lib/`: `libcarla-client.a` and every static library it links (Boost's
  compiled libraries, rpclib, Recast/Detour/DetourCrowd, libpng, zlib), found
  by walking carla-client's link interface;
- `include/`: the headers of every include directory carla-client passes on
  (LibCarla, its vendored third-party sources, Boost, rpclib, libpng, zlib),
  merged into one directory. Merging fails if two of them hold the same header
  with different contents;
- `cmake/libcarla-targets.cmake`: imported targets with the same link graph
  (so the link order is the source build's), and carla-client's transitive
  compile definitions, options and features;
- `licenses/`: CARLA's `LICENSE` and the per-component third-party notices
  collected from the sources when the prefix was built (the configure step of
  a prebuilt build writes `THIRD_PARTY_NOTICES` from them, with this
  version's header);
- `prebuilt.json`: the CARLA repository, ref, commit and version, the
  LibCarla patch id (`carla_patches`), the ABI fingerprint, and the sha256 of
  every file. `carla_patches` came without a new `format`: a manifest without
  it was built before the patches and counts as `none`, which a build with
  patches rejects; an older typesafe_carla ignores the field, and its
  downloader never asks for a patched prebuilt's name. A new format would
  only have discarded every existing prebuilt, unpatched ones included.

CI moves the prefix out of the build tree, fails if any of its text files
names the checkout, moves the build tree aside, builds the shim and the C ABI
tests from the prefix alone (`TSC_CARLA_PREBUILT_DIR`), runs them, and only
then uploads it.

**Using it.** `-DTSC_CARLA_PREBUILT=auto` (or the environment variable
`TSC_CARLA_PREBUILT=auto`) runs `tools/fetch_libcarla_prebuilt.py` at
configure time, which:

1. resolves `TSC_CARLA_GIT_REF` to its commit (`tools/resolve_carla_ref.sh`);
2. fingerprints this build's compilers (below) and forms the artifact name;
3. asks the GitHub API (`gh api`) for that artifact, taking only artifacts of
   a successful `ci.yml` run on `main` (push or schedule) of this repository
   itself, the newest first;
4. downloads it, checks the archive against the digest the API reports
   (required), the manifest's commit, ABI and patch id, and the sha256 of every file,
   and unpacks it into `<cache>/libcarla-prebuilt/<name>`, where later
   configures find it without downloading (every file is checked again; a
   changed prefix is downloaded again). `<cache>` is typesafe_carla's cache
   root, as for the launcher: `$TYPESAFE_CARLA_CACHE_DIR`, else
   `${XDG_CACHE_HOME:-~/.cache}/typesafe-carla`.

If any of this does not apply (no `gh`, not logged in — artifacts need a token
even for a public repository —, no artifact for this commit and compiler, a
fork's repository, no network), it says why and LibCarla is built from source
as before. The answer is kept in the CMake cache until the ref, the repository
or the compiler's ABI fingerprint changes, or `-DTSC_CARLA_REFRESH=ON`. A
cached prefix that no longer fits (e.g. the compiler was upgraded) is looked
up again, and LibCarla is built from source if nothing fits: `auto` never
fails the configure step. A moving `ue5-dev` has a
prebuilt only once CI has run on its current commit; pinning a commit
(`-DTSC_CARLA_GIT_REF=<sha> -DTSC_CARLA_REF_NAME=ue5-dev`) uses an older one.

**Cleaning up.** Each prefix is about 155 MB unpacked. The next download
removes cached prefixes not used for 30 days;
`tools/fetch_libcarla_prebuilt.py --prune [DAYS]` removes those not used for
DAYS days (default: all) now, and deleting `<cache>/libcarla-prebuilt` is
always safe.

**Trust.** The artifact comes over TLS from the GitHub API, authenticated with
your token, from a successful push or scheduled `ci.yml` run on `main` of this
repository (not a fork, not a pull request). The digest and per-file hashes
catch corruption and local changes, not a compromised run: a prebuilt is
exactly as trustworthy as CI on `main`, which also builds the released wheels.

`-DTSC_CARLA_PREBUILT_DIR=<prefix>` uses a given prefix (from the script, or
assembled locally). Configuring then fails, rather than linking something
else, if the prefix's ABI fingerprint is not this build's, its patch id is not
that of this checkout's `cmake/carla-patches`, or its commit is
not the one `TSC_CARLA_GIT_REF` resolves to (a full SHA is compared directly;
a branch or tag needs `git ls-remote`, once per ref like a fetch).

**What must match: the ABI fingerprint.** A prefix is only linked by the
compiler it was built with: mixing compilers was tried for a manylinux
prebuilt and rejected (it needed `libstdc++_nonshared.a` and changed runtime
behaviour). The match is on `tools/libcarla_cache_guard.sh --abi` for the
build's `CC`/`CXX` and flags, e.g.

    target=x86_64-linux-gnu
    cc=gcc 11.4.0, glibc 2.35, __SIZEOF_POINTER__=8, __SIZEOF_LONG__=8, __SIZEOF_LONG_DOUBLE__=16
    cxx=gcc 11.4.0, libstdc++ 11 (20230528) cxx11-abi=1, glibc 2.35, __SIZEOF_POINTER__=8, __SIZEOF_LONG__=8, __SIZEOF_LONG_DOUBLE__=16, __GXX_RTTI=1, __EXCEPTIONS=1

(the flags are `CMAKE_<LANG>_FLAGS` and those of the build type), which is
what static libraries and headers carry into the final link: the target, the
compilers' upstream versions (their code generation, inline functions and the
libstdc++ headers they instantiate), libstdc++'s release and dual-ABI mode
(`std::string` and `std::list` layouts), the glibc headers' version (newer
ones redirect symbols, e.g. C23 `strtol`), the data model (`-m32`), and
macros that change layouts or mangling when a flag sets them
(`_GLIBCXX_DEBUG`, `_FILE_OFFSET_BITS`, `_TIME_BITS`, `-fno-rtti`,
`-fno-exceptions`). The cache
key's `--toolchain` is stricter, as a build tree needs, and would never match
another machine: it includes the command's name (`g++-11` vs `c++`), the
distribution's package revision (`11.4.0-1ubuntu1~22.04.3`, patches within
one upstream release), and CMake and Ninja, none of which a prefix depends
on. The runtime libstdc++ (`libstdc++.so.6`) is not part of it: static
libraries bind no symbol versions; the shim's final link does that, the same
as in a source build. So an Ubuntu 22.04 machine with its GCC 11 uses the
ubuntu-22.04 leg's prefix even if a newer libstdc++ runtime is installed;
`CXX=g++-13` there, or another distribution, finds none.

## Cutting a release

`.github/workflows/release.yml` has four entry points:

```
schedule ──► drift ──┐
push to main ────────┴► release ──┐  (bump, tag, push, draft GitHub release; only with a release:* label, or a drift)
push a tag ────────────────┤
workflow_dispatch ─────────┴─► resolve ──► verify ──┬─► sdist ─────────────────────────────────┐
                                                    ├─► wheel ──► wheel-merge ──► wheel-pycarla ─┼─► publish-toolchain ──► publish ──┬─► github-release
                                                    └─► toolchain ───────────────────────────────┘                                     └─► verify-published
```

`wheel` runs once per architecture (x86_64, aarch64) and CARLA ref;
`wheel-merge` makes one wheel per architecture of them, with every ref's
native library (`tools/merge_native_wheels.py`), and checks each ref as
installed. `wheel-pycarla` and `toolchain` run once per architecture. `verify-published` installs the uploaded
version from the index it went to, and nothing else, on each architecture,
and checks it as a user gets it, for every CARLA ref it carries
(`TYPESAFE_CARLA_CARLA_REF`): `check_wheel.py --pycarla`,
`import typesafe_carla.carla` with building disabled, and a
`typesafe-codon build -release`.

`publish-toolchain` (environment `<index>-toolchain`) uploads
`typesafe-carla-toolchain`; `publish` (environment `<index>`) then uploads
`typesafe-carla`. They are separate jobs so each project has its own trusted
publisher (see One-time setup).

It is one workflow because a tag pushed with `GITHUB_TOKEN` starts no new
workflow runs: the auto-release tag is built and published by the run that
cut it.

### Everyday: merge a PR labelled `release:patch`

Every PR carries exactly one release label, which the `release label` check
(`.github/workflows/release-label.yml`) enforces: `release:major`,
`release:minor` or `release:patch` to release on merge, `release:none` to
release nothing. Give the PR one of the first three and merge it. On the push
to `main`, the `release` job:

1. reads the merged PR's labels (`release:none` or none: nothing happens; more than one level: error);
2. bumps `__version__` in `python/typesafe_carla/__init__.py` **and**
   `codon/typesafe_carla/__init__.codon` with `tools/bump_version.py <level>`;
3. resolves the latest commit of every ref of `tools/release_carla_refs.txt`
   and forms the tag `<new version>-<date of the newest of those commits>`,
   failing if the version is already tagged or on PyPI;
4. commits `chore(release): <tag>` as github-actions[bot] on top of the
   merged commit, creates the annotated tag (its message names each CARLA
   ref and SHA), pushes `main` (without force: if `main` moved meanwhile, the
   push fails) and the tag, and drafts a GitHub release with generated notes.

The rest of the run builds and publishes that tag, from the CARLA SHAs the
`release` job resolved; `github-release` publishes the draft once the
packages are on PyPI. Release cuts never run concurrently. Bump `TSC_ABI_VERSION_*` in `ffi.h` and `_ffi.codon`
in the PR itself if the C ABI changed.

### Scheduled: a CARLA ref drifted

CARLA's branches move every day, and a tag can be re-pointed: `1.0` was
built by 0.8.7 at `ecb0af47` and later moved twice, the last time to
`3ea16611`, the commit the 1.0 package was built from. Between them
`EpisodeSettings` and `Actor` gained fields. A client whose LibCarla
predates such a change may misread the server's messages or be misread by it.
So the workflow also runs daily (`schedule`). Its `drift` job
(`python tools/release_tag.py drift`) does three things:

1. reads the LibCarla commit of every ref from the latest GitHub release's
   notes, from the `LibCarla: carla-simulator/carla `<ref>` at ...@<sha>`
   lines the `release` job writes (keep their form);
2. resolves each ref of `tools/release_carla_refs.txt` to its current commit;
3. compares, for each path of `tools/release_drift_paths.txt`, its git
   object SHA at the released commit and at the current one, through GitHub's
   Git database API (`git/commits`, `git/trees`).

A path whose SHA differs, or a listed ref the release did not build, is a
drift. The paths cover the RPC messages, the sensor data and their
serializers, and the streaming protocol. A tree's SHA is the hash of its
content, so the two commits are compared as they are, whatever the history
between them: a ref moved back to an ancestor, or to a diverged commit, is
caught too. The compare API would miss both, because it follows
`base..head` history, and it lists at most 300 changed files.
Then `release` cuts a **patch** release, as a merged `release:patch` PR
would, and adds `Re-released for CARLA's wire format: <reason>` to its notes.
No drift, no release.

Run it by hand to see what the next scheduled run would decide:

```sh
GITHUB_TOKEN=$(gh auth token) python tools/release_tag.py drift
```

To watch more of LibCarla (all of `LibCarla/source/carla/client/`, say),
add its prefix to `tools/release_drift_paths.txt`.

### Hand-cut tag: another date or CARLA ref

1. Make sure `__version__` on the commit to tag is a version not yet on PyPI
   (`python tools/bump_version.py patch|minor|major|X.Y.Z` bumps both files;
   merge that without a release label).
2. Tag and push, for example:
   ```sh
   git tag -a 0.5.0-20261009 -m "Release 0.5.0-20261009"          # every listed ref
   git push origin 0.5.0-20261009
   git tag -a 0.2.0-0.10.0-20250320 -m "Release 0.2.0-0.10.0-20250320"   # 0.10.0 alone
   git push origin 0.2.0-0.10.0-20250320
   ```
   The `release` job is skipped; `resolve` checks the tag
   (`tools/release_tag.py check`) and resolves its CARLA commits. The date
   must be before today (UTC). After the upload, `github-release` creates a
   GitHub release for the tag.

### Dry run

Run **Release** manually (workflow_dispatch), with the `carla_refs` you want
(space-separated, the default first; empty: the listed refs), each resolved to
its current commit SHA, which is what is built. It builds and checks every artifact
and uploads them as workflow artifacts; with `publish=true` it also uploads to
TestPyPI (then `verify-published` installs it from there). With
`verify_only=true` it builds and uploads nothing and only runs
`verify-published` against TestPyPI, for the version on the dispatched
commit. `tests/distribution/clean_env.sh <dir with the downloaded wheels>
<port>` then checks the design's success criteria (section 44) in a clean
container against a running CARLA server: `uv sync`,
`typesafe-codon build -release main.py`, `./main`, a compile-time rejection,
and no Codon, CARLA Python package or `CODON_PATH` set up by hand.

### What every release run checks

- `verify`: the tag's version equals both `__version__`s, and the mock suite
  (C++ build, `ctest`, `pytest`) passes on the tagged commit;
- builds the sdist;
- builds a wheel per CARLA ref in manylinux_2_28 with
  `TSC_BACKEND=libcarla`, then runs `tools/check_wheel.py`; merges them and
  runs it again on the result for every ref, and checks the wheel carries
  exactly the listed refs (`--carla-refs`). That fails the release if the backend is not
  `libcarla`, the CARLA ref or commit differs from the resolved one, libpython
  is linked, the library exports anything besides `tsc_*`, or
  `_native/LICENSE.CARLA` or `_native/THIRD_PARTY_NOTICES` is missing or
  empty;
- builds the toolchain wheel and checks that the bundled Codon runs;
- `publish-toolchain` runs `twine check --strict` on every artifact (sdist,
  wheel, toolchain), so nothing is uploaded unless all of them pass, then
  publishes the toolchain (an already-published toolchain version is
  skipped); `publish` then publishes `typesafe-carla` (an existing file
  fails);
- `github-release` publishes (or, for a hand-cut tag, creates) the GitHub
  release.

### When a release fails after the tag is pushed

The tag (and for the auto path, the version bump on `main` and a draft GitHub
release) already exist, but PyPI may have nothing or only part of the files.

- **Failure before `publish-toolchain`** (verify, build or wheel checks): nothing was
  uploaded. If it was transient (a runner, network or GitHub outage), use
  **Re-run failed jobs**. If the commit or the CARLA ref is broken, abandon
  the version: delete the draft GitHub release and the tag
  (`git push origin :refs/tags/<tag>`), fix it on `main`, and release again.
  The auto path bumps to the next version, and the bump commit stays on
  `main`; that is harmless.
- **Failure in `publish-toolchain`**: `typesafe-carla` was not uploaded.
  **Re-run failed jobs**; the toolchain upload always skips existing files.
- **Failure during `publish`** (some files uploaded): **Re-run failed jobs**.
  On a re-run (`run_attempt > 1`), `resolve` lets an already-published version
  through and `typesafe-carla` is uploaded with `skip-existing`, so the
  missing files are added. Never delete a tag whose version reached PyPI: the
  version cannot be uploaded again.
- **Failure in `github-release`**: re-run it, or publish the draft by hand
  (`gh release edit <tag> --draft=false`).
- **Failure in `release` after pushing** (for example, when drafting the
  GitHub release): the tag exists, but this run built nothing. Re-running
  `release` fails because the tag exists. Delete the tag (and any draft
  release), then push it again by hand: the hand-cut path builds and
  publishes it, provided its date is before today (UTC). Otherwise, wait a
  day. The re-pushed tag resolves to the last commit of that day, which may
  be later than the SHA first recorded.

## Updating Codon

1. Update `CODON_VERSION`, the archive SHA-256 and `LICENSE_SHA256` in
   `toolchain/hatch_build.py`, `version` in `toolchain/pyproject.toml`,
   `CODON_VERSION` in `toolchain/src/typesafe_carla_toolchain/__init__.py`,
   and `SUPPORTED_CODON_SERIES` in `python/typesafe_carla/toolchain.py`.
2. Adjust the `typesafe-carla-toolchain` requirement in `pyproject.toml`.
3. Run the compile-pass/fail suites: their expected error messages are Codon's
   wording and may change between releases.

## Building from source with a different CARLA ref

Users who need a specific CARLA ref can build the sdist themselves:

```sh
CARLA_GIT_REF=<branch|tag|sha> pip install --no-binary typesafe-carla --force-reinstall typesafe-carla
```

or, in a uv project, as described in [usage.md](usage.md#which-carla).

This needs git, a C++20 compiler and network access to GitHub. CMake is
installed automatically if the system one is older than 3.27.2.
