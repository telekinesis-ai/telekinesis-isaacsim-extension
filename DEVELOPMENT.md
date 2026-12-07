# Development

This is a developer's guide to run and contribute to the extension.

## Prerequisites
- It is recommended to create a conda environment.
  ```bash
  conda create -n telekinesis-isaacsim-bridge python=3.12
  ```

- Install NVIDIA Isaac Sim 5.1.0 or later. The required Python version depends on the Isaac Sim release, match it before installing. Tested against **5.1.0.0** and **6.0.1.0**:

  | Isaac Sim | Python | Install |
  |-----------|--------|---------|
  | 5.1.0.0 | 3.11 | `pip install isaacsim[all,extscache]==5.1.0.0 --extra-index-url https://pypi.nvidia.com` |
  | 6.0.1.0 | 3.12 | `pip install isaacsim[all,extscache]==6.0.1.0 --extra-index-url https://pypi.nvidia.com` |

  6.0.1.0 is a bug-fix release over 6.0.0.x and is the recommended 6.x version to develop against.
  Note that 6.0.0 deprecated `isaacsim.sensors.camera` (the module `core/camera.py` wraps) in
  favour of `isaacsim.sensors.experimental.rtx`; it still works on 6.0.1.0 but will need migrating
  in a future Isaac Sim release.

The extension lives at:
```
exts/telekinesis.isaacsim.bridge
```

## Enable the Extension via the Extension Manager UI

1. Start Isaac Sim (type isaacsim in terminal)
2.  Open **Window ▸ Extensions ▸ Settings**.
3. Under **Extension Search Paths**, click **+** and add the absolute path to this repo's `exts` folder, e.g.:

   ```
   c:/Users/<you>/<path>/telekinesis-isaacsim-extension/exts
   ```
> Use forward slashes in paths — Kit is unreliable with Windows backslashes.
4. Search for `telekinesis.isaacsim.bridge` (Under Third Party) and enable it. Tick **Autoload** to enable it on every launch.

<details>
<summary>Force-enable the local copy when an older published version wins</summary>

Kit resolves an extension by name, so the search path added above and the Community Registry
both offer `telekinesis.isaacsim.bridge`. When an older copy is already enabled, Kit keeps it and
your local edits appear to do nothing — the giveaway is that the version shown in the Extension
Manager is not the `version` in `exts/telekinesis.isaacsim.bridge/config/extension.toml`.

The cause is usually **Autoload**, which persists the *versioned* ID rather than the extension
name. Ticking Autoload on, say, `0.1.0` writes this into
`%LOCALAPPDATA%\ov\data\Kit\Isaac-Sim Full\<kit_version>\user.config.json`:

```json
"exts": {
    "enabled": {
        "0": "telekinesis.isaacsim.bridge-0.1.0"
    }
}
```

That is a pin, not "use the newest". Every later launch enables that exact build, so installing a
newer version changes nothing — nothing ever asked for latest.

**Clearing the pin:**

1. Start Isaac Sim.
2. In the Extension Manager, disable the old version — and untick **Autoload** on it too.
   Disabling alone does not remove the pin.
3. Close Isaac Sim normally, via the window's close button or **File ▸ Exit**.
4. Start Isaac Sim again, and confirm the Extension Manager now shows your local version.
5. If not, **Window ▸ Extensions**, enable the extension under **User**
6. Also select **Autoload**

Step 3 matters: Kit rewrites `user.config.json` on a clean shutdown, which is what actually drops
the entry. Killing the process or ending it from Task Manager loses the change and the old version
comes back on the next launch.

**Swapping versions within a running session**

To switch without restarting, address both copies by their `name-version` IDs. Open **Window ▸
Script Editor** and run:

```python
import omni.kit.app

m = omni.kit.app.get_app().get_extension_manager()

m.set_extension_enabled_immediate(
    "telekinesis.isaacsim.bridge-0.1.0",
    False,
)

m.set_extension_enabled_immediate(
    "telekinesis.isaacsim.bridge-0.4.0",
    True,
)

print("ACTIVE:", m.get_enabled_extension_id("telekinesis.isaacsim.bridge"))
```

Substitute the actual versions: the first ID is the stale copy to disable, the second is the
version in your local `extension.toml`. Both must be exact — an ID that matches nothing is
ignored silently rather than raising, so the `ACTIVE:` print is how you confirm the swap took.

`_immediate` means the extension is torn down and started up in-process, so `on_shutdown()` and
`on_startup()` run and the bridge's HTTP server rebinds its port. This lasts only for the current
session — if the old version is still pinned by Autoload, the next launch goes back to it. Clear
the pin as above to make the change stick.

</details>

## Verify

Install the client-side dependencies used by the examples before running them:

```bash
pip install -r requirements.txt
```

The extension itself declares the server-side runtime dependencies in `exts/telekinesis.isaacsim.bridge/config/extension.toml`, including `fastapi`, `uvicorn`, `pydantic`, and `websockets`.

```bash
curl http://127.0.0.1:8766/status
# {"status":"OK"}
```

## Pre-merge Checks

CI runs these on every PR into `develop` or `main` and fails if any of them would change a file or
report an error. Run them locally first, from the repository root:

```bash
# Versions match CI exactly; other ruff/FastAPI versions give different results.
pip install ruff==0.15.8 pylint fastapi==0.115.7 pydantic==2.11.3

ruff check --line-length 100 --fix .
ruff format --line-length 100 .
pylint --max-line-length 100 --ignored-modules=omni,carb,isaacsim,pxr,usd --disable=duplicate-code,attribute-defined-outside-init,import-outside-toplevel,unused-argument,broad-exception-caught,protected-access,too-many-arguments,too-many-positional-arguments,too-many-locals,too-many-public-methods,too-many-instance-attributes,too-many-lines,too-many-branches,too-many-statements,too-many-boolean-expressions exts/telekinesis.isaacsim.bridge/telekinesis examples
python scripts/generate_openapi.py
```

Then commit whatever changed, including `public/openapi.json`. `ruff format` does not wrap long
docstrings or comments; pylint reports those as `line-too-long` and they must be wrapped by hand.

A PR into `main` (a release) additionally needs:

- `version` in `exts/telekinesis.isaacsim.bridge/config/extension.toml` set to a version that
  has no `v<VERSION>` tag yet. CI bumps `develop` to the next patch version after each release,
  so this only needs changing for a minor or major release;
- a dated `## [<VERSION>]` section in `exts/telekinesis.isaacsim.bridge/docs/CHANGELOG.md`.
  After a release, CI opens it as `## [<VERSION>] - Unreleased`; replace `Unreleased` with the
  release date.

To upgrade ruff or FastAPI, change the version in both this section and
`.github/workflows/ci.yml`, then rerun all of the above and commit the result.

## Automated Deployment (CI)

`.github/workflows/ci.yml` automates the checks and the release below.

| Trigger | Job | What it does |
|---|---|---|
| PR into `develop` or `main` | `verify-lint` | `ruff check`, `ruff format --check`, `pylint`, and fails if `public/openapi.json` is not regenerated and committed |
| PR into `main` | `verify-release-version` | Fails if tag `v<VERSION>` already exists or `CHANGELOG.md` has no `## [<VERSION>]` section |
| Push to `main` | `release` | Packages the ZIP, creates tag `v<VERSION>` on the pushed commit, publishes the GitHub release with the changelog section and ZIP, merges `main` back into `develop`, then bumps `develop` to the next patch version with a `## [<NEXT>] - Unreleased` changelog section |

The `release` job does nothing if tag `v<VERSION>` already exists, so pushes to `main` without a
version bump are safe.

With CI, a release is:

1. On `develop`: fill in the `## [<VERSION>]` changelog section and replace `Unreleased` with the
   date (for a minor or major release, also set `version` in `extension.toml` and rename the
   section), regenerate `public/openapi.json`, push.
2. Open a PR `develop` → `main` and **squash merge** it once checks pass.
3. CI tags, releases, reconnects `develop` and bumps it to the next patch version. NVIDIA's
   crawler picks the release up nightly.

One-time GitHub setup, in addition to [2.1](#21-one-time-repository-setup):

- **Settings ▸ Actions ▸ General ▸ Workflow permissions**: *Read and write permissions*.
- `develop` must accept direct pushes from the workflow's `GITHUB_TOKEN`, which cannot be added
  to a bypass list. If a branch protection rule or ruleset blocks direct pushes to `develop`, the
  final reconnect and bump steps fail (the release itself is already published by then); run
  `git checkout develop && git merge main && git push origin develop` by hand instead, then bump
  `version` and add the next `## [<NEXT>] - Unreleased` changelog section.
- Optional: **Settings ▸ Environments ▸ `release`** ▸ add required reviewers to make every
  release wait for a manual approval.

## Manual Deployment

Follow the steps below to release a new version of the extension without CI.

### 1. Linting, Static Checks and API Docs Generation

Run the [Pre-merge Checks](#pre-merge-checks) before merging to main. On successful completion,
merge to main, and proceed to release.
<details>
<summary>Why these Pylint checks are ignored</summary>

`--ignored-modules` tells Pylint not to fully resolve
`omni`, `carb`, `isaacsim`, `pxr`, and `usd` (the Isaac robot schema lives in
`usd.schema.isaac`).

These packages are provided by Isaac Sim. Without Isaac Sim installed,
Pylint may report unresolved imports or fail to inspect `pxr` members.
That is expected and is not necessarily a real code issue.

Every disabled check is intentional:

- `duplicate-code`: example scripts intentionally repeat small helpers and
  argument-parsing boilerplate so each example remains standalone.
- `attribute-defined-outside-init`: Kit initializes extension state in
  `on_startup()` rather than `__init__()`.
- `import-outside-toplevel`: Isaac Sim modules are imported lazily so some
  modules can still be imported outside Isaac Sim.
- `unused-argument`: required by FastAPI route signatures and Kit callbacks.
- `broad-exception-caught`: broad exceptions are translated into typed errors
  at application boundaries.
- `protected-access`: used where Isaac Sim currently provides no public accessor.
- `too-many-arguments` and `too-many-positional-arguments`: assembly functions
  genuinely require several robot, stage, mount, and offset parameters.
- `too-many-locals`: applies to the same orchestration functions.
- `too-many-branches`, `too-many-statements` and `too-many-boolean-expressions`: blocking joint
  moves (`move_j`) and drive authoring (`_author_missing_drives`) validate and step through one
  linear flow that reads clearer in one place than split into single-use helpers.
- `too-many-public-methods` and `too-many-instance-attributes`: service classes
  intentionally mirror Isaac Sim APIs and Kit subscription state.
- `too-many-lines`: `routers.py` intentionally keeps the full API route surface
  in one file.

`ruff check` handles style, unused imports, and import ordering.
`ruff format` formats the code.
`pylint` performs broader static checks.

CI runs these checks on every PR (see **Automated Deployment (CI)**). CI additionally disables
`import-error`, since Isaac Sim is not installed on the runner.

</details>


### 2. Prepare the release

#### 2.1. One-time repository setup

The repository must be public and carry the `omniverse-kit-extension` topic — that topic is how
NVIDIA's nightly crawler finds the extension at all. Both are set once, from the repo page on
github.com.

**Make the repository public**

1. Go to **Settings ▸ General** and scroll to **Danger Zone**.
2. Click **Change visibility ▸ Change to public**, then confirm by typing the repository name.

Going public is not practically reversible: once the code is out, it can be cloned, cached, and
indexed by third parties, and switching back to private later does not retract those copies.
Check the *whole history* rather than just the current files first — a credential deleted in a
later commit is still readable in the commit that added it.

**Add the topic**

1. On the repo's **Code** tab, click the gear icon next to **About** in the right-hand sidebar.
2. Type `omniverse-kit-extension` into **Topics**, press Enter, then **Save changes**.

Confirm the sidebar now shows the topic as a chip and the label beside the repo name reads
**Public**.

Then check the metadata in `exts/telekinesis.isaacsim.bridge/config/extension.toml`:

- package name and version are correct;
- repository URL is correct;
- supported Kit, Python, and platform targets are declared.

#### 2.2. Sync `main` and `develop`

Do this before bumping anything, so the release is cut from an up-to-date branch and any
hotfix that landed on `main` is already in `develop`.

```bash
git fetch origin

git checkout main
git pull --ff-only origin main

git checkout develop
git pull --ff-only origin develop

# Bring any hotfixes/changes on main into develop first.
git merge main
git push origin develop
```

`--ff-only` is deliberate: it fails instead of creating a surprise merge commit when your
local branch has drifted, so you find out before the release rather than during it.

#### 2.3. Bump the version and package

1. Bump `version` in `exts/telekinesis.isaacsim.bridge/config/extension.toml`, then read it
   back so the rest of the steps can reuse it:

```powershell
$VERSION = python -c "import tomllib; print(tomllib.load(open('exts/telekinesis.isaacsim.bridge/config/extension.toml','rb'))['package']['version'])"
Write-Host "VERSION=$VERSION"
```

2. Add a `## [$VERSION]` section to `exts/telekinesis.isaacsim.bridge/docs/CHANGELOG.md`, and
   document any new routes in `exts/telekinesis.isaacsim.bridge/docs/README.md` (WebSocket
   routes especially — they never appear in the generated OpenAPI spec).

3. Commit the bump on `develop` and push it, so the squash below picks it up:

```bash
git add exts/telekinesis.isaacsim.bridge/config/extension.toml exts/telekinesis.isaacsim.bridge/docs
git commit -m "Release v$VERSION"
git push origin develop
```

4. Package the extension from the repository root using the helper script (use git bash within
   the conda environment if PowerShell fails):

```bash
bash -x scripts/package-extension.sh
```

The script creates a ZIP archive under `packages/` using the release naming convention:

```text
telekinesis-ai-telekinesis-isaacsim-extension-windows-x86_64-v<VERSION>.zip
```

#### 2.4. Release `develop` into `main`, then tag

```bash
git checkout main
git merge --squash develop
git commit -m "Merged develop into main"
git push origin main

# Tag the release commit that now exists ON MAIN.
git tag -a "v$VERSION" -m "Release v$VERSION"
git push origin "v$VERSION"

# IMPORTANT: reconnect the histories.
git checkout develop
git merge main
git push origin develop
```

Two things here are easy to get wrong:

- **Tag after the squash, not before.** `git merge --squash` creates a *new* commit on `main`
  rather than replaying develop's. A tag created on `develop` beforehand points at a commit
  that is not the released one, and the GitHub release then attaches to the wrong revision.
- **Reconnect the histories afterwards.** A squash merge leaves no merge commit, so git still
  considers `develop` unmerged and the next release re-offers every commit already on `main`.
  The closing `git checkout develop && git merge main` is what prevents that.

#### 2.5. Publish the GitHub release

The tag must already be pushed (previous step) — the release attaches to the existing tag rather
than creating a new one.

1. Go to the repo's **Releases** page and click **Draft a new release**.
2. In the **Choose a tag** dropdown, pick the existing `v$VERSION` tag. It must appear in the
   list already; if GitHub instead offers to *create* it, the tag was never pushed — go back to
   step 2.4. Do not let this page create the tag, or it will point at the branch head rather
   than the squashed release commit.
3. Set the release title to `v$VERSION`.
4. Paste the `## [$VERSION]` section of
   `exts/telekinesis.isaacsim.bridge/docs/CHANGELOG.md` into the description.
5. Drag `packages/telekinesis-ai-telekinesis-isaacsim-extension-windows-x86_64-v$VERSION.zip`
   into the **Attach binaries** area and wait for the upload to finish before publishing — a
   release published mid-upload lists no asset, and NVIDIA's crawler needs the ZIP.
6. Leave **Set as a pre-release** unticked, then click **Publish release**.

Verify on the Releases page that the release is tagged `v$VERSION`, is marked **Latest**, and
lists the ZIP under **Assets**.

Sanity-check that the tag exists on the remote and points where you expect:

```bash
git ls-remote --tags origin | grep "v$VERSION"
git log -1 --oneline "v$VERSION"
```

NVIDIA's publishing pipeline runs nightly. Check the Community Registry the following day and search for:

```text
telekinesis.isaacsim.bridge
```

### 2.6. Official NVIDIA references

- Publishing: https://docs.omniverse.nvidia.com/kit/docs/kit-extension-template-cpp/latest/index.html#publishing
- Community Registry: https://docs.omniverse.nvidia.com/kit/docs/kit-registry-reference/latest/community/extensions.html
- Extension metadata and compatibility: https://docs.omniverse.nvidia.com/kit/docs/kit-manual/latest/guide/extensions_advanced.html

## Error Handling

Errors always come back as `{"detail": "..."}` with one of the status codes below. That holds on the camera image routes too, which answer `application/octet-stream` on success (see **Camera image payloads** in the extension's `docs/README.md`) but JSON on failure, so a client picks how to read a response by its content type rather than by its status alone. Every failure the bridge anticipates raises `fastapi.HTTPException` with one of these codes (at the point in `comm/services/*.py` where the failure is detected); anything unanticipated falls through to a global handler in `comm/server.py` that still returns this same JSON shape at `500`, instead of a bare-text crash.

This follows FastAPI's own conventions rather than a separate error-code standard: `fastapi.HTTPException` is used directly wherever a service detects a specific failure, and `422` is left as FastAPI/pydantic's automatic default for request-body validation errors (missing/wrong-typed fields) rather than overridden. The specific case-to-code choices below (e.g. "no stage open" -> `409`, "bind/import failed" -> `422`) are this app's own convention, informed by common REST practice -- neither RFC 9110 nor the FastAPI docs prescribe a decision rule for picking among codes for a given case, they only define what each code generically means. See [FastAPI's error-handling docs](https://fastapi.tiangolo.com/tutorial/handling-errors/) and [RFC 9110 §15](https://www.rfc-editor.org/rfc/rfc9110.html#name-status-codes) for those definitions.

| Status | When we use it |
|---|---|
| `400` | The client sent a specific value that is invalid  |
| `404` | The referenced resource — an articulation_id or prim_path — is not currently registered/present. Nothing wrong with the request itself, the thing it points at just doesn't exist. |
| `409` | A prerequisite isn't met for this operation right now (no USD stage open) |
| `422` | The request was well-formed but semantically failed -- either FastAPI/pydantic's own automatic validation (missing/wrong-typed field), or an operation that couldn't complete for a deeper reason (a prim that won't bind, a URDF that fails to import) |
| `500` | The global exception-handler backstop for anything not explicitly translated |
| `501` | Routes mirrored from the spec but not wired up yet (`not_implemented()`) |



## Implementation Notes

- **Camera images are binary.** `POST /cameras/{id}/capture` and the `rgb`/`rgba`/`depth`/`pointcloud` getters answer one binary frame (`comm/binary.py`) rather than JSON nested lists. Because requests run on Isaac's own loop, the seconds a JSON encode of a 720p frame took were seconds in which nothing rendered or stepped. `core/camera.py` therefore hands render outputs back as C-contiguous host numpy, and the routers encode them; every other camera read stays JSON-ready Python.
- **Single-threaded on Isaac's loop.** All requests run on Isaac Sim's own asyncio loop - no extra threads. Blocking moves yield with `next_update_async()` so the server stays responsive to other requests while a move is in progress.
- **Device IDs are stable.** IDs are 1-based (`articulation1`, `articulation2`, …) and the same prim path always gets the same ID across repeated `PUT` calls. Each device prim stores its ID and the settings only the bridge holds as `telekinesis:<kind>:<name>` attributes, and `BridgeServer.restore_devices` re-registers them when a stage is opened, holding every request until it is done. Every device service derives from `DeviceRegistry` (`comm/services/device_registry.py`), which owns the ID table, ID allocation, the stored attributes and the restore loop; a service implements `restore_device` by calling its own create with what the prim stores. The attribute names and the ID format are an on-disk format in saved stages.
- **Assembly is idempotent.** `POST /articulations/{id}/assemble_robot` for the same arm+gripper pair is a no-op; it returns `already_assembled=true`. The registry is cleared when the stage changes, and the assembly records are rebuilt from the stage's mount joints when a saved stage is restored.
- **Devices follow their prims.** `BridgeServer` listens to the open stage's `Usd.Notice.ObjectsChanged` (never globally: Isaac Sim tools such as the Robot Inspector edit stages of their own on worker threads), and after any change that adds, removes or renames prims, `DeviceRegistry.unregister_removed_devices` drops every device whose prim is gone, together with its assemblies. Kit has no per-prim delete event, and a `DeletePrims` command callback would miss `stage.RemovePrim`, renames and undo. The check runs on Isaac's loop (`call_soon_threadsafe`) rather than inside the notice, because USD sends the notice mid-change, on the thread that made it, and releasing a device can edit the stage. Then `ArticulationService.rebind_devices_after_prims_removed` rebinds what the removal broke. A physics prim removed while the timeline plays invalidates the one physics view every articulation reads through (Isaac Sim does not support that removal, and builds a new view only when the timeline starts), and Isaac Sim's own `is_physics_handle_valid` does not notice, which is why `SingleArticulation.handles_initialized` also checks the view. An arm whose merged gripper was removed has its handle released, because Isaac Sim revives a handle on every play with the joints it was first initialized with.
- **URDF import.** Pass `urdf_path` in the `PUT /articulations` body to have the bridge import the URDF and place it at `prim_path` automatically.
