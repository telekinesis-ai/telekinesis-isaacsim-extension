# Telekinesis Isaac Sim Extension: feature gap analysis, Batch 1 (Installation and Connectivity)

Audit date: 2026-11-30. Scope: Batch 1 only. This document records gaps. It proposes no implementation and no architecture change.

## Audited versions

| Item | Telekinesis | Wandelbots |
|---|---|---|
| Repository | `telekinesis-ai/telekinesis-isaacsim-extension` | `wandelbotsgmbh/wandelbots-isaacsim-extension` (public mirror; local clone) |
| Branch | `develop` | `main` |
| Commit | `f72ed8f447b0f3e01eaabacae06fe378c76d7ce4` ("Updated version and changelog") | `4226a2eb8ceb02a1eef1ad6e5145e85496d14c27` ("chore: New release 2.76.7", 2026-10-26) |
| Extension ID / version | `telekinesis.isaacsim.bridge` **0.12.1** (`extension.toml:2-3`) | `wandelbots.omni` **2.76.7** (`extension.toml`; same as the docs release notes and `openapi.json`) |
| Isaac Sim versions | Documented: 6.0 and 5.1 (`README.md:3`). Tested per `DEVELOPMENT.md:11-18`: 5.1.0.0 and 6.0.1.0 | Docs: 5.1, 6.0.1, 6.1.0 ([installation](https://docs.wandelbots.com/simulation/installation), [compatibility](https://docs.wandelbots.com/nova/26.8/compatibility)). The GitHub README badges still show 4.5/5.0/5.1 |
| Backend | Telekinesis Isaac Sim Server, `http://127.0.0.1:6000/telekinesis-isaacsim-server/v1` (`global_variables.py:24`) | Wandelbots NOVA 26.8 (local, VM, bare-metal or cloud) |

No Isaac Sim instance was run during this audit. Every status is based on static code and documentation evidence (see Limitations).

## Method

1. **Wandelbots feature extraction.** Sources were the official docs (`docs.wandelbots.com`, fetched as Markdown on 2026-11-30, including the four reference URLs and the pages they link to), the official OpenAPI spec, and the official repository at tag 2.76.7: README, `extension.toml`, package README, CHANGELOG and Python sources.
2. **Telekinesis audit.** I read `extension.toml`, `extension.py`, `global_variables.py`, `comm/server.py`, `comm/listening.py`, `comm/isaacsim_server_client.py`, `comm/services/general.py`, `comm/services/poses.py` (connection parts), `comm/routers.py` (general and nucleus), `ui/isaacsim_server_window.py`, `ui/add_pose_from_joint_positions_window.py`, the READMEs, `DEVELOPMENT.md`, `CHANGELOG.md`, `ci.yml`, `package-extension.sh`, `requirements.txt` and `examples/` (connectivity-related). Each feature was traced from its menu, window or route to the code that implements it.
3. **Mapping.** A *NOVA instance* is treated as the analogue of the *Telekinesis Isaac Sim Server*, since both are the backend the extension connects to. The *Wandelbots Extension API* (Kit `omni.services` on 8011/8211) is treated as the analogue of the *Telekinesis bridge API* (uvicorn on 127.0.0.1:8766). Where the two designs differ (cells, cloud accounts), the row says so instead of forcing a match.
4. **Evidence classes.**
   - *Documented*: stated in the official docs, the official README or package README, or `extension.toml`.
   - *Partial evidence*: found only in the CHANGELOG or in source code (an implementation detail or undocumented UI), or the docs cover the topic only indirectly.
   - *Recommended*: not checked against Wandelbots; it is an engineering requirement drawn from this audit.
5. **Status.** A *Yes* or *Partial* status always cites code. Rows marked "N/A" in the test column have nothing to test. Implementation and testing are kept separate: the *Test and validation evidence* column records automated or manual verification only.

## Summary

| Metric | Count |
|---|---|
| Total rows | 71 |
| Wandelbots features (Documented + Partial evidence) | 66 |
| … Documented | 47 |
| … Partial evidence | 19 |
| Fully implemented in Telekinesis (Yes), all Wandelbots features | 14 (Documented: 9, Partial evidence: 5) |
| Partially implemented (Partial), all Wandelbots features | 15 (Documented: 11, Partial evidence: 4) |
| Missing (No), all Wandelbots features | 37 (Documented: 27, Partial evidence: 10) |
| Unverified | 0 |
| Additional recommended features | 5 (status: Yes 1, Partial 1, No 3) |

**Main gaps, by theme:**

- **Configurability.** The bridge host and port, and the server URL, are module constants (`global_variables.py:20-24`). No setting, preference page, CLI override or persistence exists (B1-CON-03, B1-CFG-01…05, B1-API-02/03).
- **Remote and cloud backends.** Only a fixed local server is supported. There is no TLS, no authentication, no instance list and no cloud sign-in (B1-CON-03…12). This matches the README, which says the bridge is "localhost-only … no authentication" (`README.md:58-59`). Telekinesis has these gaps by design today; they are not defects.
- **Compatibility.** There is no Kit or Isaac Sim version constraint in `extension.toml`, no compatibility matrix, no server version check and no User-Agent (B1-INS-04/08, B1-CON-26/27).
- **Install robustness.** Python dependencies are installed online and unpinned at enable time (`extension.toml:33-35`). Only a Windows-named archive is released (B1-INS-02/06).
- **Status and recovery.** The status light is binary and refreshes only when the window opens or Connect is pressed. A server restart needs a manual Connect (B1-CON-16/21).
- **Testing.** The repository has no automated tests for any Batch 1 feature. CI runs ruff, pylint, an OpenAPI diff and a release version gate only (`ci.yml`). Wandelbots ships a Kit startup test and 74 unit test files (B1-INS-14, B1-REC-01).

## Overlooked existing Telekinesis functionality

These capabilities exist in code but are under-documented, or have no Wandelbots counterpart:

1. **Self-healing listener.** The bridge reopens its port when Windows closes the listening socket under uvicorn (`comm/listening.py:35-90`, `comm/server.py:131-135`, CHANGELOG 0.12.1 notes). See B1-REC-05.
2. **Reachability tracking in the client.** `IsaacSimServerClient` records `reachable` after every request and fires `on_reachability_changed` (`isaacsim_server_client.py:49-52,271-278`). The *Add Pose From Joint Positions* window uses it to lock its controls (`add_pose_from_joint_positions_window.py:77,249`). The server window does not use it (B1-CON-16).
3. **Lazy robot registration.** A robot is loaded on the server the first time a pose needs it, with its TCPs pushed to the server (`poses.py:1435-1481`), so Connect is needed only after a server restart.
4. **Mapping of server errors to bridge errors.** A server 404 becomes 422 with "press Connect" guidance, and an unreachable server becomes 503 (`poses.py:1662-1678`).
5. **Requests held during device restore.** Every API request waits while devices are restored from a reopened stage (`server.py:267-270`), so clients never get ids that are about to be invalidated.
6. **Persistent Kit settings over the API.** The simulation service writes carb settings, including `/persistent/simulation/minFrameRate` (`comm/services/simulation.py:42,220`). The mechanism for persisting settings already exists in the codebase, although no connection setting uses it.
7. **CI release discipline.** PRs to `main` must bump the version and add a matching CHANGELOG section. Releases are created from that section (`ci.yml:37-99`). The OpenAPI spec must be regenerated (`ci.yml:32-35`).
8. **Multi-client HTTP access.** Clients in several processes can control different devices at the same time (`server.py` module docstring, "Multi-process control").

## Findings that need attention regardless of gap closure

- **Docs and code disagree.** `docs/README.md:220-222` says the light "is red until you press **Connect** … red with the reason beside it". Since 0.11.1 the window checks the server when it opens and shows no reason (`isaacsim_server_window.py:90-93,126-137`; `CHANGELOG.md:178-181`). See B1-REC-04.
- **Stub routes in the API spec.** The five `/nucleus/*` routes are published in OpenAPI but return 501 (`routers.py:1140-1170`). See B1-API-14.
- **Undeclared Kit dependencies.** `omni.kit.actions.core`, `omni.kit.menu.utils` and `omni.timeline` are imported (`extension.py:26-38`) but not declared in `extension.toml`. See B1-INS-05.
- **Linux claim without a Linux package.** `README.md` badges claim Linux, but the release job builds only `…-windows-x86_64-v<ver>.zip` (`ci.yml:95`, `package-extension.sh:9`).

## Excluded or deferred (assumed covered by the Deployment & Cloud checklist)

These Wandelbots capabilities are documented but are infrastructure rather than extension features. They are not given their own rows. I did not have the Deployment & Cloud checklist, so the overlap could not be confirmed.

- Exposing the extension API through Microsoft DevTunnel ([installation](https://docs.wandelbots.com/simulation/installation)).
- Robot Pad viewport streaming over WebRTC, with ports 49100/TCP and 47998/UDP ([viewport](https://docs.wandelbots.com/simulation/viewport)).
- Provisioning cloud instances and cloud network and firewall requirements (443 HTTPS/WSS). Rows B1-CON-04 and B1-CON-12 cover only the extension-side client and UI.
- NOVA OS apps reaching the backend at `http://api-gateway:8080` ([isaac-sim-vscode](https://docs.wandelbots.com/developer/isaac-sim-vscode)).

## Wandelbots source discrepancies (recorded, not resolved)

1. **Default API port.** The docs say 8011 ([support-tools](https://docs.wandelbots.com/simulation/support-tools)). The package README and the `extension.toml` comment say 8211, with 8011 as the fallback.
2. **Isaac Sim versions.** The docs say 5.1, 6.0.1 and 6.1.0. The GitHub README badges say 4.5, 5.0 and 5.1.
3. **Repository field.** `extension.toml` `repository` points to an internal host (`code.wabo.run`). The public repo is a mirror.

## Audit limitations

- **Telekinesis Isaac Sim Server source not available.** It was not found in the workspace (`telekinesis`, `telekinesis-platform`, `synapse`, `isaac-sim-client` and `simulator-plugin` were searched for `telekinesis-isaacsim-server`). Server-side facts (version route, authentication, cell concept) come only from the extension's client code and docs. B1-CON-27 is "No" because the extension makes no version check; whether the server exposes a version is unverified.
- **No runtime verification.** Isaac Sim was not launched, so startup, port binding, UI behaviour and live registry availability were not exercised. Statuses are based on static evidence.
- **Wandelbots code read selectively.** The Wandelbots repo is a prebuilt mirror. Only the connectivity-related modules were read (`extension.py`, `utils/auth.py`, `utils/oauth_device_flow.py`, `utils/api.py`, `utils/hosts.py`, `utils/database.py`, `instances/*`, `ui/instances/*` excerpts, `ui/preferences/*` excerpts, `core/networks/*`, `diagnose/*`, `router/v2/base.py`). Behaviour that exists only in other modules may be missed.
- **Local clone age.** The Wandelbots clone was last updated on 2026-11-11. The docs agree that 2.76.7 is the latest release as of 2026-11-30.
- **Docs are unversioned.** The `/simulation/*` pages carry no version in their URL, and their content can change after this audit.
- **Telekinesis commit drift.** The audited commit (`f72ed8f`) is newer than the git snapshot shown at session start (`84d23e8`).
- **Missing checklist.** The Deployment & Cloud checklist was not available to cross-check for duplicates.

## Feature table (abridged; full columns in `isaacsim_batch_01_gap_analysis.csv`)

| ID | Category | Feature | WB evidence | TK status | Missing functionality |
|---|---|---|---|---|---|
| B1-INS-01 | Installation › Installation methods | Install from Isaac Sim Extension Manager (online registry) | Documented | **Yes** | None for the install step itself. Registry publication is a manual step (DEVELOPMENT.md:385-389); not verified live in this audit. |
| B1-INS-02 | Installation › Installation methods | Offline install from a release archive via extension search path | Documented | **Partial** | No end-user offline-install guide; only a Windows-named zip is published although README claims Linux; Python deps are fetched online on first enable (see B1-INS-06), so the archive alone does not install offline. |
| B1-INS-03 | Installation › Supported Isaac Sim versions | Documented supported Isaac Sim versions | Documented | **Yes** | Isaac Sim 6.1.0 not listed/tested (WB lists it). README badge says 6.0, DEVELOPMENT says 6.0.1.0 — minor inconsistency. |
| B1-INS-04 | Installation › Supported Isaac Sim versions | Per-Kit / per-Python build targets in extension metadata | Documented | **No** | No machine-readable compatibility: Kit will try to load the extension on any Isaac Sim version. (Pure-Python code, so separate builds may be unnecessary, but a Kit/app version constraint is absent.) |
| B1-INS-05 | Installation › Extension dependencies | Kit extension dependencies declared, with version constraints | Documented | **Partial** | Dependencies are declared but no version constraints; omni.kit.actions.core / omni.kit.menu.utils / omni.timeline are imported (extension.py:26-38) but not declared. |
| B1-INS-06 | Installation › Extension dependencies | Bundled (pre-installed) Python dependencies | Documented | **Partial** | Dependencies are installed from the online index at enable time and unpinned: no offline enable, and a new FastAPI/pydantic release can change behaviour (CI pins fastapi==0.115.7/pydantic==2.11.3, ci.yml:24, but the extension does not). |
| B1-INS-07 | Installation › Extension dependencies | Documented backend/companion prerequisite | Documented | **Partial** | No install instructions or version requirement for the Telekinesis Isaac Sim Server in this repo (only its start command). CHANGELOG 0.11.x/0.12.0 notes require a specific server version (e.g. 'plan_* routes', TKCHG:139) but no compatible-version statement. |
| B1-INS-08 | Installation › Extension version compatibility | Extension ↔ backend version compatibility matrix | Documented | **No** | No matrix linking extension versions to Telekinesis Isaac Sim Server versions or Isaac Sim versions. |
| B1-INS-09 | Installation › Activation and deactivation | Enable/disable with clean startup and shutdown | Partial evidence | **Yes** | No automated test of enable→disable→enable (port rebind, no leaked subscriptions). |
| B1-INS-10 | Installation › Activation and deactivation | Autoload / version-pin guidance | Partial evidence | **Yes** | Guidance is in the developer guide only, not in end-user docs (README.md). |
| B1-INS-11 | Installation › Extension updates | Update / revert to another extension version | Partial evidence | **Partial** | Releases and changelog exist; no user-facing update/revert procedure and no compatibility guidance (B1-INS-08). Registry publication not automated. |
| B1-INS-12 | Installation › Installation verification | API health and version endpoints for install verification | Documented | **Yes** | None (same contract as WB). |
| B1-INS-13 | Installation › Installation verification | In-app version display (About dialog) | Documented | **No** | No version shown in the extension UI (only via Extension Manager or GET /version). |
| B1-INS-14 | Installation › Installation verification | Automated startup / unit tests run by Kit test runner | Documented | **No** | No startup test and no unit tests for connectivity code (IsaacSimServerClient, listening.py, server window). |
| B1-INS-15 | Installation › Installation verification | Install troubleshooting documentation | Documented | **Partial** | No user-facing troubleshooting section (port 8766 already in use, pip install failure at enable, server not reachable). |
| B1-INS-16 | Installation › System requirements | Documented OS / GPU / driver requirements | Documented | **Partial** | No hardware/driver requirements stated (could defer to NVIDIA Isaac Sim requirements). |
| B1-CON-01 | Server connectivity › Connecting to a backend instance | Connection window opened from the extension menu | Documented | **Yes** | Menu entry shows no open/ticked indicator (WB added one in 2.18.0). |
| B1-CON-02 | Server connectivity › Local instance connectivity | Connect to a backend on the local machine | Documented | **Yes** | Local only at a fixed address/port (see B1-CON-03, B1-CFG-04). |
| B1-CON-03 | Server connectivity › Remote instance connectivity | Connect to a backend on another host (custom host/port) | Documented | **No** | No way to target a server on another host or port without editing source. |
| B1-CON-04 | Server connectivity › Cloud instance connectivity | List and connect to cloud-hosted backend instances | Documented | **No** | Extension-side cloud listing/connection absent. (Hosting the backend in the cloud is infrastructure, assumed covered by the Deployment & Cloud checklist; only the extension-side client is assessed here.) |
| B1-CON-05 | Server connectivity › Connection configuration | Secure transport (HTTPS / WSS) to the backend | Documented | **No** | No TLS option for the server connection (acceptable for localhost; required for any remote backend). |
| B1-CON-06 | Server connectivity › Authentication | Interactive sign-in via OAuth2 device-code flow | Documented | **No** | No authentication to the backend (consistent with a localhost-only server; becomes required with B1-CON-03/04). |
| B1-CON-07 | Server connectivity › Authentication | Token persistence, refresh and invalidation on 401 | Partial evidence | **No** | No credential handling (depends on B1-CON-06). |
| B1-CON-08 | Server connectivity › Authentication | Sign out | Partial evidence | **No** | Depends on B1-CON-06. |
| B1-CON-09 | Server connectivity › Authentication | Multiple authentication providers/environments (Auth0, Entra ID) | Partial evidence | **No** | Depends on B1-CON-06. |
| B1-CON-10 | Server connectivity › Instance discovery and selection | Manually add / remove backend instances (persisted list) | Documented | **No** | Single hard-coded backend; no list, add/remove, or validation. |
| B1-CON-11 | Server connectivity › Instance discovery and selection | Discover backend hosts referenced by the open stage | Partial evidence | **No** | Stage does not record which server it was connected to. |
| B1-CON-12 | Server connectivity › Instance discovery and selection | Start / stop a cloud instance from the extension | Partial evidence | **No** | Not present. Overlap check: backend lifecycle is likely in the Deployment & Cloud checklist; listed here only as an extension UI control. |
| B1-CON-13 | Server connectivity › Cell discovery and selection | Discover cells / controllers / motion groups on a backend | Documented | **No** | Telekinesis server has no cell concept; server robots are never listed to the user. |
| B1-CON-14 | Server connectivity › Cell discovery and selection | Select instance and cell in tools | Documented | **No** | Not applicable to the current single-server, no-cell design; listed for completeness. |
| B1-CON-15 | Server connectivity › Connecting robots | Bind a stage robot to a backend robot | Documented | **Partial** | Binding is automatic for all robots added with Add Robot; no per-robot choice, no binding for robots without a stored class name, no per-robot status. |
| B1-CON-16 | Server connectivity › Connection status indication | Connection status indicator | Documented | **Partial** | Binary only (no incompatible / no-robots state); no reason text; status is not updated between window opens even though the client tracks reachability (exts/telekinesis.isaacsim.bridge/telekinesis/isaacsim/bridge/comm/isaacsim_server_client.py:271-278) — the window does not subscribe to on_reachability_changed. |
| B1-CON-17 | Server connectivity › Connection status indication | Lock dependent controls while backend is unreachable | Partial evidence | **Yes** | Only the Add Pose From Joint Positions window does this; the callback is a single slot (on_reachability_changed), so a second subscriber would overwrite the first. |
| B1-CON-18 | Server connectivity › Connection status indication | Robot model mismatch warning | Documented | **No** | No check that the stage robot matches the server's model. |
| B1-CON-19 | Server connectivity › Connection status indication | Manual refresh of connection data | Partial evidence | **Yes** | None material (Connect doubles as refresh). |
| B1-CON-20 | Server connectivity › Disconnection and reconnection | Explicit disconnect | Documented | **No** | No disconnect; server robots are only deleted when replaced on the next Connect (exts/telekinesis.isaacsim.bridge/telekinesis/isaacsim/bridge/comm/services/poses.py:1471-1479). |
| B1-CON-21 | Server connectivity › Disconnection and reconnection | Automatic reconnection of streams with back-off | Partial evidence | **Partial** | After a server restart the robots are not re-registered automatically; user must press Connect (or the next pose request fails with 422). |
| B1-CON-22 | Server connectivity › Disconnection and reconnection | Remember connection state across sessions | Partial evidence | **Partial** | Server ids survive in the stage but are invalid after a server restart; no server address is stored. |
| B1-CON-23 | Server connectivity › Connection error handling | Actionable connection error messages | Documented | **Yes** | Status label no longer shows the reason (removed in 0.11.1, TKCHG:178-181) while docs still say it does (docs/README.md:221-222). |
| B1-CON-24 | Server connectivity › Connection error handling | Short reachability probe timeout | Partial evidence | **Partial** | A server that accepts the connection but hangs keeps the status unknown for up to 60 s; timeout is not configurable. |
| B1-CON-25 | Server connectivity › Connection error handling | Connection test script | Documented | **Partial** | Tests only the bridge; no script checks the Telekinesis Isaac Sim Server or the bridge→server path. |
| B1-CON-26 | Server connectivity › Connection configuration | Client identification header (User-Agent with versions) | Partial evidence | **No** | Server cannot tell which extension version is calling (useful for compatibility checks and support). |
| B1-CON-27 | Server connectivity › Compatibility validation | Backend version check against a minimum version | Partial evidence | **No** | No server version check; feature mismatches surface as 404/422 at use time (e.g. plan_* routes, TKCHG:139). |
| B1-CFG-01 | Configuration › Extension settings | Settings page in Isaac Sim Preferences | Documented | **No** | No user-editable settings for bridge host/port or server URL. |
| B1-CFG-02 | Configuration › Configuration persistence | Persist connection configuration across restarts | Documented | **No** | Nothing connection-related is persisted (there is nothing configurable to persist). |
| B1-CFG-03 | Configuration › Default configuration | Defaults declared as overridable settings | Documented | **Partial** | Defaults are hard-coded constants, not settings. |
| B1-CFG-04 | Configuration › Server URL management | Edit / normalise backend URL | Documented | **No** | URL is display-only. |
| B1-CFG-05 | Configuration › Configuration persistence | Configuration via command-line / kit settings | Documented | **No** | No launch-time override for bridge port, bind address or server URL. |
| B1-CFG-06 | Configuration › Compatibility validation | Configuration validation with clear errors | Partial evidence | **No** | N/A until settings exist (B1-CFG-01). |
| B1-API-01 | Extension API › Starting and stopping the API service | API starts with the extension and stops with it | Documented | **Yes** | None (no separate start/stop control in either product). |
| B1-API-02 | Extension API › API configuration | Configurable API port | Documented | **No** | Port fixed at 8766. |
| B1-API-03 | Extension API › API configuration | Fallback / discovery when the default port is busy | Documented | **No** | A busy port leaves the extension without an API and only a log line; no fallback, no UI notification. |
| B1-API-04 | Extension API › API configuration | HTTPS for the extension API | Documented | **No** | No TLS (acceptable while bound to loopback; needed if B1-API-05 changes). |
| B1-API-05 | Extension API › API accessibility | API reachable from other machines (e.g. backend → Isaac Sim) | Documented | **No** | Deliberately loopback-only; no opt-in to bind another interface. (Tunnel/network exposure, e.g. DevTunnel, assumed covered by the Deployment & Cloud checklist.) |
| B1-API-06 | Extension API › External application connectivity | Browser clients (CORS) | Partial evidence | **No** | Browser apps on another origin are blocked. |
| B1-API-07 | Extension API › External application connectivity | Client SDK / package for external programs | Documented | **Partial** | No packaged client library in this repo (Synapse is referenced as the consumer in server.py docstring, not verified here). |
| B1-API-08 | Extension API › API configuration | API authentication endpoint (token injection) | Documented | **No** | No API auth of any kind (by design for trusted local clients). |
| B1-API-09 | Extension API › API accessibility | Interactive API documentation | Documented | **Yes** | None. |
| B1-API-10 | Extension API › API accessibility | Menu shortcut to the API docs | Documented | **No** | Users must know the URL. |
| B1-API-11 | Extension API › API configuration | Published OpenAPI specification | Documented | **Yes** | None. (WebSocket routes are documented in prose only, docs/README.md:420-432 — inherent OpenAPI limit.) |
| B1-API-12 | Extension API › API configuration | Versioned API base path | Documented | **No** | No version prefix; 0.12.0 renamed routes in place (TKCHG:15-21). |
| B1-API-13 | Extension API › API accessibility | Consistent error response contract | Partial evidence | **Yes** | None. |
| B1-API-14 | Extension API › API configuration | Nucleus server and token endpoints | Documented | **No** | Routes are stubs (501). Registered in OpenAPI, so clients see them as available. |
| B1-SUP-01 | Support & diagnostics › Connection troubleshooting | Diagnose package export | Documented | **No** | No support bundle; users must collect logs manually. |
| B1-SUP-02 | Support & diagnostics › Connection troubleshooting | Menu links to documentation and portal | Partial evidence | **No** | No in-app link to docs. |
| B1-SUP-03 | Support & diagnostics › Connection troubleshooting | Log filtering snippet | Documented | **No** | No snippet, although a consistent [bridge] prefix exists. |
| B1-REC-01 | Server connectivity › Connection error handling | Automated tests for the connectivity layer | Recommended | **No** | No tests. |
| B1-REC-02 | Extension API › Starting and stopping the API service | User notification when the bridge API fails to start | Recommended | **No** | Failure visible only in the console log. |
| B1-REC-03 | Server connectivity › Connection status indication | Bridge /status reports backend reachability | Recommended | **No** | External clients cannot tell whether pose/IK features will work. |
| B1-REC-04 | Installation › Installation verification | Keep user docs consistent with connection UI behaviour | Recommended | **Partial** | Stale documentation of the connection window. |
| B1-REC-05 | Extension API › API accessibility | Self-healing API listener | Recommended | **Yes** | No automated test. |
