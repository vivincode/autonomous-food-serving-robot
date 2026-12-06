# WebSocket & Dashboard Protocol

All live control and telemetry messages use JSON over WebSocket (Core 0). Detailed schemas will be finalized in Phase 8.

## Robot -> Dashboard (`status` message)
- Core state, `mapType` (`fixed` | `dynamic`), `mode` (`manual` | `autonomous`), `capabilities` (`dynamicMap: false` until Tier 3), map bounds, localization confidence, battery (optional).
- **Tray Status fields:**
  - `tray.raw`: raw digital pin level (`0` or `1`)
  - `tray.confirmedState`: `ITEM_PRESENT` | `ITEM_ABSENT` | `UNKNOWN`
  - `tray.sensorStatus`: `OK` | `DISABLED` | `UNSTABLE` | `FAULT`
  - `tray.deliveryState`: `WAITING_FOR_ITEM` | `ITEM_PRESENT` | `DELIVERY_READY` | `NAVIGATING_TO_TABLE` | `ARRIVED_AT_TABLE` | `WAITING_FOR_ITEM_REMOVAL` | `ITEM_REMOVED` | `RETURNING_HOME` | `HOME_ARRIVED`
  - `tray.autoReturnEnabled`: `true` | `false` (default `false` unless explicitly configured)
  - `tray.badge`: `ITEM PRESENT` | `ITEM REMOVED` | `WAITING FOR ITEM` | `WAITING FOR CUSTOMER` | `RETURNING HOME` | `SENSOR ERROR`

## Dashboard -> Robot (commands)
- Existing commands: `drive`, `set_map_type`, `set_mode`, `save`, `load`, `clear_map`, `goto`, `pause`, `resume`, `estop`, `mark`.
- **Tray & Return-Home commands:**
  - `set_auto_return`: `{ "cmd": "set_auto_return", "enabled": true|false }`
  - `return_home`: `{ "cmd": "return_home" }` (subject to all existing A*, obstacle, localization, and E-stop safety checks)
