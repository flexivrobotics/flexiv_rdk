# Guidance for generating Flexiv robot control code in this repository

Scope: This file captures repository-specific, API-accurate knowledge for LLMs that generate Python control scripts using `flexivrdk`.

## 0) Authoritative References
- RDK Manual: https://www.flexiv.com/software/rdk/manual
- API Documentation (latest): https://www.flexiv.com/software/rdk/api
- Python package page: https://pypi.org/project/flexivrdk
- Primitive catalog and documentation: https://primitive.flexiv.com/primitives/en/3.12/rizon4/index.html (RDK v1.10 works with robot software v3.12)

Use these sources for API behavior details and argument meaning when in doubt.

## 0.1) C++ and Python API Parity
- In this project, Python RDK is generated from pybind bindings of C++ RDK.
- Function names and function documentation are expected to match between C++ and Python APIs.
- Generation rule: if Python docs are sparse, use the corresponding C++ API docs as canonical backup for names, parameters, and semantics.
- Verification rule: before emitting a Python API call, verify parameter count, optionality, and fixed-size container constraints against API docs or headers.
- Priority references for verification: API docs first, then C++ headers (for exact sizes/types when docs are ambiguous).

## 1) Preferred Script Pattern (Python)
- Use examples under `example_py/` as style reference.
- Typical imports:
  - `import argparse`
  - `import time`
  - `import logging`
  - `import flexivrdk`
- Typical flow:
  1. Parse `robot_sn` argument.
  2. `robot = flexivrdk.Robot(robot_sn)`. If secure connection is enabled on the robot, pass the folder of the client credentials exported from it: `flexivrdk.Robot(robot_sn, credentials_dir=path)`. Never hardcode that path in a shared script; read it from user input or the environment.
  3. If `robot.fault()`: call `robot.ClearFault()` and handle failure.
  4. `robot.Enable()` and wait until `robot.operational()`.
  5. `robot.SwitchMode(flexivrdk.Mode.NRT_PRIMITIVE_EXECUTION)`.
  6. Execute primitives with `robot.ExecutePrimitive(name, params)`.
  7. Wait for primitive completion using the primitive's documented Default Transition Condition (only use `reachedTarget` when that is the documented default for the active primitive).
  8. End with `robot.Stop()`.

## 2) Primitive Execution Conventions
- Use explicit primitive names such as `Home`, `MoveJ`, `MoveL`.
- For each primitive call, pass a Python dict as parameter map.
- Keep transitions explicit in code (sequential primitive calls) unless user asks for asynchronous behavior.
- Primitive transition rule:
  - Each primitive exposes a set of primitive states as listed in Primitive State Parameters.
  - In most cases, use the primitive's documented Default Transition Condition. But other Primitive State Parameters can also be used as transition conditions.
  - Do not assume `reachedTarget` is the only valid transition condition for all primitives.
- Polling loop pattern:
  - `states = robot.primitive_states()`
  - check the documented state key(s) for the active primitive
  - `time.sleep(0.1-1.0)` in the loop

## 3) Data Type Mapping for `ExecutePrimitive`
Map plan-like values to RDK Python objects:
- `JPOS` -> `flexivrdk.JPos(q_m, q_e)` or `flexivrdk.JPos(q_m)`
- `COORD` -> `flexivrdk.Coord(position, orientation, ref_frame, ref_q_m, ref_q_e)`
- `ARRAY_COORD` -> Python list of `flexivrdk.Coord(...)`
- Scalar types:
  - `BOOL` -> `bool`
  - `INT` -> `int`
  - `DOUBLE` -> `float`
  - `TYPE` -> `str`
  - `VEC_3d` -> Python list/array length 3

### 3.1) Fixed-Size Argument Checklist (Pybind)
- Treat constructor/type hints with fixed sizes as strict runtime requirements.
- For list-like arguments, validate expected length before code generation (for example, 7 for arm `q_m`, 6 for external-axis `q_e`).
- If an argument is optional, prefer omitting it over passing an empty list or placeholder with wrong size.

## 4) Critical `Coord` Rule (Do Not Omit Fields)
From `include/flexiv/rdk/data.hpp`, `Coord` consists of 5 members in order:
1. `position`
2. `orientation`
3. `ref_frame`
4. `ref_q_m`
5. `ref_q_e`

Generation rule:
- If source data provides all five fields, populate all five in `flexivrdk.Coord(...)`.
- Do not silently drop `ref_q_m` or `ref_q_e`.

## 5) Units Guidance
- Library-level note in headers: RDK data structures use SI length unit `[m]`.
- RDK API rule: always send Cartesian distances in meters.
- Primitive-documentation caveat: some primitive pages may show distance parameters in mm.
  - If source values are in mm, convert to meters before calling RDK.
  - If source values are already in meters, do not convert.

## 5.1) Upright Posture Convention
- The robot upright posture is defined as all joint positions being 0.

## 5.2) Euler Readback Normalization
- Robot Euler orientation readback is normalized to the range [-180, 180] degrees.
- If an Euler angle increases past 180, it wraps to -180. If it decreases past -180, it wraps to 180.
- This wraparound does not indicate a different physical orientation; it is only a different representation of the same rotation.
- When comparing Euler angles from commanded values versus robot readback, compare with wraparound awareness instead of raw numeric equality.

## 6) Safety and Robustness Defaults
- Always include fault clear path before enabling.
- Always wait for operational state before switching mode or sending primitives.
- Use try/except and log exceptions with the stdlib `logging` module.
- Avoid busy-spin loops; include `time.sleep(...)` in polling loops.
- Keep command sequence deterministic and human-readable.
- Numeric inputs are validated: NaN and Inf values are rejected with `std::invalid_argument` in C++, raised as `ValueError` in Python. The exception is where the API docs define infinity as meaningful, e.g. `SetMaxContactWrench([float("inf")] * 6)` disables the max contact wrench regulation. Never use NaN as an "unset" marker.
- Real-time (RT) streaming functions only log a warning when commands arrive late and do not throw. C++ RT loops must poll `robot.reached_timeliness_failure_limit()` (next to the `robot.fault()` check) and stop when it returns true.
- `Safety(robot)` reads the safety settings (`default_limits()`, `current_limits()`, `safety_inputs()`) without a password; use it when nothing is changed. Changing a safety setting needs `Safety(robot, password)`, where the password is the robot's Elements admin password, verified by the robot. Never hardcode it; read it from user input or the environment. Never retry a rejected password in a loop: after 5 incorrect passwords in a row the robot rejects every password, the correct one included, for a while, and the error message says for how long.
- The robot stays operational in reduced state, see `robot.reduced()`. It returns true as soon as the robot starts switching from normal to reduced state, about 0.5 s before the robot enforces the reduced safety limits, which `Safety(robot).current_limits()` lists for joints, TCP, power and momentum (the `*_reduced` fields). Motion primitives such as `MoveJ`, `MoveL` and `MovePTP` slow down to the reduced joint and TCP velocity limits by themselves. In the joint and Cartesian control modes, real-time and non-real-time alike, the robot follows the commands as they are and faults if they still exceed the reduced limits once the switch is done: as soon as `robot.reduced()` returns true, slow these commands down to within the reduced limits.

## 7) Output Style for Generated Scripts
- Prefer one self-contained runnable script per task.
- Include short comments only for non-obvious behavior.
- Keep numeric trajectory data hardcoded only when user explicitly asks for hardcoding.
- Do not parse external plan files if the user asks for hardcoded primitive calls.

## 8) Repository Anchors
- Python examples: `example_py/`
- Agent primitive-only reference: `example_py/AGENT_REFERENCE_primitives_only.py`
- Primitive tutorial reference: `example_py/basics3_primitive_execution.py`
- Core data type definitions: `include/flexiv/rdk/data.hpp`
- Repo readme and setup guide: `README.md`

## 9) Minimal Skeleton
```python
import argparse
import time
import logging
import flexivrdk


def wait_default_transition(robot, state_key="reachedTarget", dt=0.2):
    # Use the primitive's documented Default Transition Condition as state_key.
    while not robot.primitive_states()[state_key]:
        time.sleep(dt)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("robot_sn")
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="[%(levelname)s] %(message)s")
    logger = logging.getLogger("LLMGenerated")
    try:
        robot = flexivrdk.Robot(args.robot_sn)

        if robot.fault():
            logger.warning("Fault detected, clearing")
            if not robot.ClearFault():
                raise RuntimeError("Cannot clear fault")

        robot.Enable()
        while not robot.operational():
            time.sleep(1)

        robot.SwitchMode(flexivrdk.Mode.NRT_PRIMITIVE_EXECUTION)

        robot.ExecutePrimitive("Home", {})
        wait_default_transition(robot, "reachedTarget")

        # Add other primitive calls here.

        robot.Stop()

    except Exception as e:
        logger.error(f"Unhandled exception: {e}")
        raise


if __name__ == "__main__":
    main()
```
