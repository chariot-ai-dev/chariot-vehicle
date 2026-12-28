# chariot-vehicle

MAVLink connector: the L2 side of the L1 vehicle boundary.

| | |
|---|---|
| Boundary | L2 vehicle connector |
| Governing docs | [CH-DES-001-vehicle-and-motion-control](https://github.com/chariot-ai-dev/chariot-docs/blob/main/design/CH-DES-001-vehicle-and-motion-control.md), [CH-SEC-001-security-architecture](https://github.com/chariot-ai-dev/chariot-docs/blob/main/security/CH-SEC-001-security-architecture.md) |
| Layout decision | [ADR-005](https://github.com/chariot-ai-dev/chariot-docs/blob/main/adr/ADR-005-repository-layout-and-locks.md), [CH-ARC-002](https://github.com/chariot-ai-dev/chariot-docs/blob/main/architecture/CH-ARC-002-platform-and-repositories.md) |
| Prototype provenance | chariot_ws/packages/mavlink |
| Status | Skeleton. No code migrated yet; each move is its own PR with a [migration record](https://github.com/chariot-ai-dev/chariot-docs/blob/main/migration/README.md). |

## Layout

| Path | Purpose |
|---|---|
| `mavproto/` | MAVLink protocol library |
| `mavcore/` | transport, terminator and failsafe rules |
| `system/` | .art for the MavLink (fd owner) and MavCtrl nodes |
| `src/` | node implementations |
| `cli/` | mavcli |
| `test/` | unit, node, protocol and SITL tests (board and HIL fixtures live in chariot-firmware) |

## Rules

- Depends only on `chariot-contracts`, the pinned platform (Theia/Artheia), and libraries approved in `chariot/manifests/dependencies.yaml`. No production dependency on chariot-workbench, chariot-testing or chariot-learning.
- System compositions live in the `chariot` master, not here.
- No binaries, model weights, datasets or key material in Git: artefacts are referenced by id and hash.
