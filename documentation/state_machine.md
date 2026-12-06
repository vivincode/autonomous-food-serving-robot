# System State Machine Architecture & Failsafe Design

Implemented in [`firmware/lib/robot_core/state_machine.h`](../firmware/lib/robot_core/state_machine.h) and [`firmware/lib/robot_core/state_machine.cpp`](../firmware/lib/robot_core/state_machine.cpp), and executed at 100 Hz on Core 1 inside [`firmware/src/main.cpp`](../firmware/src/main.cpp).

---

## 1. Core State Machine (with Priority Failsafe Overrides)

Every control tick (`RobotStateMachine::step()`), safety conditions are evaluated in strict priority order before any motion or delivery transition is permitted:

1. **Priority 1 — `EMERGENCY_STOP` (FAILSAFE):** Software E-Stop button or hardware E-Stop trigger immediately cuts PWM (`motors_allowed = false`), parks servo safely, and locks the robot until operator confirmation (`clear_estop(true)`).
2. **Priority 2 — `LOCALIZATION_ERROR` / `SENSOR_ERROR` (FAILSAFE):** Low localization confidence (`< 30%`) or ultrasonic/IMU timeout stops motors and rolls back active delivery.
3. **Priority 3 — `COMM_TIMEOUT` (FAILSAFE):** Missing WebSocket heartbeat for `> 2000 ms` zeroes motor commands immediately without changing the operator's saved plan.
4. **Priority 4 — `OBSTACLE_DETECTED` (FAILSAFE):** Any obstacle inside `0.30 m` stops forward motion immediately (clearing only past `0.36 m` hysteresis) and triggers `REPLANNING` around the obstruction.

```mermaid
stateDiagram-v2
    [*] --> BOOT
    BOOT --> INITIALIZING
    INITIALIZING --> IDLE : finish_boot_and_init(ok=true)
    INITIALIZING --> SENSOR_ERROR : IMU/Init Failed

    IDLE --> MANUAL_MAPPING : Joystick / Drive Cmd
    MANUAL_MAPPING --> IDLE : drive(0,0) / Stop

    IDLE --> AUTONOMOUS_MAPPING : Start Auto-Map
    AUTONOMOUS_MAPPING --> IDLE : Complete Mapping / Stop

    IDLE --> PLANNING : Goto Table / Return Home
    PLANNING --> NAVIGATING : A* Path Found
    PLANNING --> IDLE : No Safe Path

    NAVIGATING --> OBSTACLE_DETECTED : US Distance < 0.30 m
    OBSTACLE_DETECTED --> REPLANNING : Servo Avoid Scan
    REPLANNING --> NAVIGATING : Alternate A* Path Found
    REPLANNING --> IDLE : Replan Limit / Blocked

    NAVIGATING --> ARRIVED : Goal Reached
    ARRIVED --> IDLE : Task Complete / Reset
    IDLE --> PAUSED : Pause
    PAUSED --> IDLE : Stop / Resume

    state FAILSAFE {
        EMERGENCY_STOP
        SENSOR_ERROR
        LOCALIZATION_ERROR
    }
    NAVIGATING --> EMERGENCY_STOP : E-Stop Trigger
    MANUAL_MAPPING --> EMERGENCY_STOP : E-Stop Trigger
    AUTONOMOUS_MAPPING --> EMERGENCY_STOP : E-Stop Trigger
    EMERGENCY_STOP --> IDLE : clear_estop(confirm=true)
```

---

## 2. Delivery & Tray IR State Machine (`DeliveryState`)

| State | Trigger to Enter | Action / Buzzer (`GPIO 41`) | Next State Transition |
|---|---|---|---|
| `WAITING_FOR_ITEM` | Boot / Home Reset / Item absent | Tray empty; waits for IR detection | -> `ITEM_PRESENT` (`GPIO 40` debounced 800 ms) |
| `ITEM_PRESENT` | Confirmed item placed on tray | Plays `ITEM_PRESENT` chime (140 ms) | -> `DELIVERY_READY` |
| `DELIVERY_READY` | `IDLE` or `ARRIVED` with item present | Ready for Table selection | -> `NAVIGATING_TO_TABLE` (`GOTO_TABLE`) |
| `NAVIGATING_TO_TABLE` | Valid A* path planned to table `(sx, sy)` | Drives at capped speed; monitors obstacles | -> `ARRIVED_AT_TABLE` on goal reached |
| `ARRIVED_AT_TABLE` | Goal approach pose reached | Plays `TABLE_ARRIVED` double-chime | -> `WAITING_FOR_ITEM_REMOVAL` |
| `WAITING_FOR_ITEM_REMOVAL` | Table reached | Gentle `REMINDER_WAIT` chirp every 5 s | -> `ITEM_REMOVED` after 2000 ms empty tray |
| `ITEM_REMOVED` | Customer removes tray item | Plays `ITEM_REMOVED` double-chime | -> `RETURNING_HOME` (if Auto-Return ON) |
| `RETURNING_HOME` | Auto-return or **Return Home** command | Plans A* path to active `HOME` pose | -> `HOME_ARRIVED` on arrival |
| `HOME_ARRIVED` | Home pose reached | Plays `HOME_ARRIVED` chime (200 ms) | -> `WAITING_FOR_ITEM` / `IDLE` |

*Note: When `Require Tray Item (IR) to Start` is unchecked (`expo: true`), `start_expo_delivery_to_table()` permits empty-tray table demonstrations while retaining every ultrasonic, localization, communication, and E-Stop failsafe.*
