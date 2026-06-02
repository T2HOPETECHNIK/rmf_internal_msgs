# SCAS (Smart Cart API Server) — Analysis for CGH Simulation

_Date: 2026-04-15_

## Overview
SCAS (`smart_cart_api_server`, package name `smart-cart-api-server`) is a FastAPI
sidecar that sits between physical "smart carts" / tablets and the RMF api-server.
It authorises who may open which cart compartment at which robot/waypoint, relays
cart-status updates, and signals destination completions back to RMF.

It is **not a ROS2 node**, not a fleet adapter, and is not in the fleet-adapter
command path. It runs as a standalone HTTP service on port **9090** alongside
rmf-web. In production it is deployed as `rmf-web-scas` (Kubernetes Deployment,
ingress path `/rmf/scas/v1`). The only CGH fleet that functionally uses it is
**MC-CSSD (STERI-*)**, via the `rmf_milkrun_delivery` smart-cart flow; MC-Linen
and OT do not call into SCAS.

## Architecture / Flow
```
 Tablet/NFC reader on cart ──HTTPS──> SCAS :9090
                                       │
                                       ├─ GET  /smart-cart-access/{cardId}  ─> rmf-web api-server :8000
                                       ├─ GET  /tasks/robot_task_states…    ─> api-server (robot_status)
                                       ├─ GET  /tasks/{task_id}             ─> api-server
                                       ├─ POST /tasks/…/completed           ─> api-server (destination_complete)
                                       └─ (optional) Keycloak admin API (user existence check)
                                       │
                                       v
                              RMF core (ROS2) / fleet adapter
                              (adapter drives STERI robot)
```
- Cart tablet reads an NFC card → POSTs `/compartment_authorization` with
  `cartId` + `cardId`.
- SCAS queries api-server for the robot (= cart) state, resolves card→user ADID
  via an api-server plugin endpoint `/smart-cart-access/{card_id}`
  (and historically via `CardId.csv`, now commented out), optionally verifies
  the user exists in Keycloak, and returns authorised/unauthorised
  compartments.
- Cart reports progress (`/cart_status_update`, `/destination_complete`) which
  SCAS forwards to RMF as task updates so the milkrun plugin can advance to
  the next destination.

## API Endpoints
| Method | Path                               | Purpose                                                       | Body/Model             |
|--------|------------------------------------|---------------------------------------------------------------|------------------------|
| POST   | `/compartment_authorization`       | Authorise compartments for card at current cart location      | AuthorizationRequest → AuthorizationResponse |
| POST   | `/cart_status_update`              | Push cart-state update (locked/unlocked/etc.) to RMF          | CartStatus             |
| POST   | `/destination_complete`            | Notify RMF that cart finished a waypoint                      | DestinationComplete    |
| GET    | `/robot_status/{robot_id}`         | Proxy robot/task-state from RMF api-server                    | → RobotStatus          |
| GET    | `/task_status/{task_id}`           | Proxy task-state from RMF api-server                          | → TaskStatus           |
| POST   | `/get_token`                       | (mock only) issue JWT                                         | Credentials → TokenResponse |

Auth: every real endpoint depends on `get_auth_headers`; header is forwarded
verbatim to api-server. When `ENABLE_KEYCLOAK` is unset, SCAS sends an empty
`Authorization` header downstream (api-server must have auth disabled).

## Dependencies
From `pyproject.toml` (Python 3.10.x only):
- `fastapi`, `uvicorn[standard]`
- `aiohttp ^3.9.5` (forward calls + Keycloak admin)
- `parse`, `lark`
- `api_server` (rmf-web api-server, git, `deploy/hammer-humble`)
  — imported for shared models (`api_server.models.*`).
- Dev: `pytest`, `pytest-asyncio<1.0`, `pytest-cov`.

## Configuration
Environment variables:
| Var | Required | Meaning |
|-----|----------|---------|
| `RMF_SCAS_CARD_ID_CSV` | yes | Path to CardId.csv (even if the CSV lookup is currently bypassed, startup reads it) |
| `API_SERVER_URL` | no, default `http://localhost:8000/` | rmf-web api-server URL |
| `ENABLE_KEYCLOAK` | no | If set (any value), enables Keycloak token passthrough + user existence check |
| `KEYCLOAK_SERVER_URL` | if `ENABLE_KEYCLOAK` | Keycloak base URL |
| `KEYCLOAK_REALM_NAME` | if `ENABLE_KEYCLOAK` | Realm to query |
| `USE_HARDCODED_KEYCLOAK_CREDS` | no (test-only) | Uses baked-in `smart_cart` client-credentials flow against `cghromivsapp01` |
| `KEYCLOAK_CONFIG_PATH` | deprecated | Path currently overridden by the two envs above |

Files:
- `CardId.csv` — card number → waypoint access list (now largely unused at
  runtime; `compartment_authorization.py` fetches access from api-server
  `/smart-cart-access/{cardId}` instead). Kept for fall-back branch.
- `keycloak_config.json` — only parsed for schema; real values come from env
  vars (`parse_config.py` returns early with envs before opening the file).

## Mock vs Production server
`smart_cart_api_server/endpoints/endpoints.py` is production. `tools/mock_server.py`
is an older stand-alone FastAPI with:
- hard-coded `get_compartment_authorization` returning `authorized=["top"]`,
- trivial `verify_token` (always True),
- mock `/get_token` that accepts admin/admin.
Useful as a drop-in for simulation integration: no Keycloak, no api-server, no
CardId.csv needed. Not wired to anything; a separate `uvicorn` invocation of
`smart_cart_api_server.tools.mock_server:app` would run it.

## Simulation Integration Plan
Can SCAS run against the sim api-server on :8000? **Yes, with caveats.**
1. **Port**: SCAS default `:9090` does not clash with anything `start_cgh_sim.sh`
   launches today (api-server :8000, dashboard :3000, trajectory-server :8006,
   MQTT :1883, MiR mocks :2200x).
2. **Keycloak skippable?** Yes — leave `ENABLE_KEYCLOAK` unset; SCAS logs
   "No keycloak_connection. Authorization header will be left empty." The
   sim api-server currently runs with auth disabled, so empty Authorization
   is accepted.
3. **CardId.csv**: a valid path is mandatory at startup (the CSV class is
   instantiated unconditionally). Using the repo file `CardId.csv` is fine.
   For real authorisations, the runtime branch uses api-server
   `/smart-cart-access/{cardId}`; we'd need to either (a) populate that
   endpoint via the `smart_cart_access` aiohttp plugin already registered on
   api-server (pulled in at install — see Phase 5 notes), or (b) swap the
   controller for the CSV fallback (commented-out code below the early
   return), or (c) run `tools/mock_server.py` instead for deterministic
   stubbed auth.
4. **`start_cgh_sim.sh` launcher?** Not required for existing end-to-end tests —
   MC-Linen and OT never call SCAS. A new optional flag (e.g. `--with-scas`)
   would be needed only when testing STERI milkrun auth flows. Proposed
   launcher: `cd src/smart_cart_api_server && PYTHONNOUSERSITE=1
   RMF_SCAS_CARD_ID_CSV=$PWD/CardId.csv API_SERVER_URL=http://localhost:8000/
   .venv/bin/python -m smart_cart_api_server`. Needs its own venv on
   Python 3.10.
5. **Python version gotcha**: pyproject pins `>=3.10.4,<3.11.0`. Default
   python3 on snw-ttsh is 3.10 (ok), but the CGH_Sim top-level build uses
   system ROS2 python; pin SCAS to its own venv to avoid conflict with
   `numpy<2.0` + `setuptools==58.2.0` pins.
6. **Required CardId.csv entries (if CSV fallback enabled)**: one row per
   card-number with waypoint list including CSSD waypoints STERI can reach.
   Current `CardId.csv` already has entries (e.g. card `20763`) whose
   `waypoints` span `MC_CSSD_1A..2E`, `MC_CSSD_Charger_*`, parkings.

## Does the STERI / MC-CSSD adapter block on SCAS?
**No (as currently configured).** Searching `src/SNW-CGH/cgh_adapters/` and
`src/SNW-CGH/cgh/config/cgh/*.yaml` for `scas|smart_cart|9090|card_id` returns
**zero hits**. The `rmf_milkrun_delivery` plugin advances based on RMF task
phases; SCAS is an external actor that mutates cart state and confirms
destination completion on the cart's behalf. Without SCAS, tasks still get
dispatched and the robot still drives, but "human approves at compartment"
semantics never fire — the cart simply never receives
`/compartment_authorization` responses and the tablet UI has nothing to show.
Whether the robot waits at a waypoint for an auth depends on the milkrun
plugin's `wait_until` action; with our mock robot auto-completing missions,
the adapter will not hang.

## Open Questions
- **Auto-approve possible?** Yes: either run `tools/mock_server.py` (hard-coded
  authorised compartment), or set the production endpoints against an
  api-server plugin that always returns a permissive
  `/smart-cart-access/{card_id}`. A 5-line patch to
  `controllers/compartment_authorization.py` returning `True`
  unconditionally would also work but violates the src-edit policy.
- **Which api-server plugin registers `/smart-cart-access/{card_id}`?**
  `aiohttp` was installed for `smart_cart_access` in Phase 5 — needs a
  closer look at `rmf-web/packages/api-server` config to confirm the
  endpoint is actually mounted in our sim build, or if CSV fallback is
  the only viable path for sim.
- **Does MC-CSSD `rmf_milkrun_delivery` plugin wait on a SCAS ack per
  destination, or is the ack purely cart-side (tablet→SCAS→RMF task
  complete)?** Needs tracing `cgh_fleet_adapter_mir_actions`
  MilkrunDelivery → plan phases.
- **Which branch of `snw-scas` vs this in-tree copy is canonical?** `.repos`
  files reference `throwaway/scas-sim` and `git@github.com:T2HOPETECHNIK/snw-scas.git`;
  the checked-in `src/smart_cart_api_server/` may be ahead or behind.
- **Does OT or MC-Linen need SCAS at all?** Code search says no. Confirm
  with production team before integrating.
- **Keycloak hardcoded creds in `parse_config.py`** point at
  `cghromivsapp01.ses.shsu.com.sg` — rotate; unsafe to leave in sim image
  even if unused.

## Files of interest (absolute paths)
- `/home/snw-ttsh/CGH_Sim/src/smart_cart_api_server/smart_cart_api_server/endpoints/endpoints.py`
- `/home/snw-ttsh/CGH_Sim/src/smart_cart_api_server/smart_cart_api_server/controllers/compartment_authorization.py`
- `/home/snw-ttsh/CGH_Sim/src/smart_cart_api_server/smart_cart_api_server/keycloak/parse_config.py`
- `/home/snw-ttsh/CGH_Sim/src/smart_cart_api_server/smart_cart_api_server/tools/mock_server.py`
- `/home/snw-ttsh/CGH_Sim/src/smart_cart_api_server/CardId.csv`
- `/home/snw-ttsh/CGH_Sim/src/smart_cart_api_server/pyproject.toml`
- `/home/snw-ttsh/CGH_Sim/src/SNW-CGH/rmf-deployment/templates/rmf-web-modules.yaml`  (k8s deployment spec, :9090)


## Integration Complete (2026-04-15)

SCAS wired into `start_cgh_sim.sh` and running end-to-end with `--fleet all`.

- Mode: **production** (`smart_cart_api_server.endpoints.endpoints:app`), not the mock. No patches to src/ required.
- Poetry installed to `~/.local/bin/poetry` (v2.3.4); `poetry install` succeeded in-place (api-server git dep resolved).
- `start_scas` / `stop_scas` functions added to `start_cgh_sim.sh`, wired into `start_fleet_all` / `stop_fleet_all`, gated by `$NO_WEB`, status line added.
- Verified after full `stop` + `start --fleet all`: `/docs` HTTP 200, `POST /compartment_authorization` HTTP 200 (returns `false` against live sim api-server — expected: no `/smart-cart-access/{cardId}` plugin is registered, so the card is unresolved; the SCAS→api-server call path itself works).
- Endpoints live at :9090: `/compartment_authorization`, `/cart_status_update`, `/destination_complete`, `/robot_status/{robot_id}`, `/task_status/{task_id}`.
