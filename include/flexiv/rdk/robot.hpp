/**
 * @file robot.hpp
 * @copyright Copyright (C) 2016-2025 Flexiv Ltd. All Rights Reserved.
 */

#ifndef FLEXIV_RDK_ROBOT_HPP_
#define FLEXIV_RDK_ROBOT_HPP_

#include "data.hpp"
#include "mode.hpp"
#include <vector>
#include <memory>
#include <exception>
#include <map>

namespace flexiv {
namespace rdk {

/**
 * @class Robot
 * @brief Main interface to control the robot, containing several function categories and background
 * services.
 * @note Thread safety: all functions of this class are thread-safe and can be called concurrently
 * from multiple threads. Thread safety does not imply ordering though: when several threads command
 * the robot at the same time, the order in which their commands reach the robot is undefined, so
 * external synchronization is needed if a specific order is required.
 */
class RDK_API Robot
{
public:
    /**
     * @brief [Blocking] Instantiate the robot control interface. RDK services will be started and
     * establish connection with the target robot.
     * @param[in] robot_sn Serial number of the robot to connect. The accepted formats are:
     * "Rizon 4s-123456" and "Rizon4s-123456". The part after the separator may only contain ASCII
     * letters and digits.
     * @param[in] network_interface_whitelist Limit the local network interface(s) that this program
     * uses to try to establish connection with the specified robot. The whitelisted network
     * interface is defined by its associated IPv4 address. For example, {"10.42.0.1",
     * "192.168.2.102"}. If left empty, all available network interfaces will be tried when
     * searching for the specified robot. See Network Interfaces below.
     * @param[in] verbose Enable/disable info and warning prints.
     * @param[in] lite Whether to create a lite instance. See details below. A lite instance sends
     * its own heartbeat to the robot, so it works without a normal instance connected.
     * @param[in] credentials_dir Folder holding the client credentials exported from the robot,
     * required when Secure RDK connection is enabled on the robot. Leave empty to connect to a
     * robot that does not have it enabled. See Secure Connection below.
     * @throw std::invalid_argument if the format of [robot_sn] is invalid, or a credential file is
     * missing from [credentials_dir], or the credentials belong to another robot.
     * @throw std::runtime_error if the initialization sequence failed.
     * @throw std::logic_error if the connected robot lacks a valid RDK license, or is incompatible
     * with this RDK library version, or is an unsupported robot model.
     * @warning This constructor blocks until the initialization sequence is successfully finished
     * and connection with the robot is established.
     * @warning [network_interface_whitelist] is NOT an access control: it does not restrict which
     * hosts can talk to this program. Unless secure connection is used, the connection to the robot
     * is neither authenticated nor encrypted, so any host on the same subnet can read the robot
     * states and commands, and impersonate the robot. Without secure connection, keep the robot and
     * the computer running this program on an isolated network that no untrusted host can reach.
     * @par Network Interfaces
     * This program only exchanges data with robot addresses that are in the subnet of one of the
     * computer's network interfaces, or of one of the whitelisted interfaces if
     * [network_interface_whitelist] is given. The robot must therefore be on a directly connected
     * subnet: a robot that can only be reached through a router is not found. A robot announces the
     * IP addresses of all its network ports. If another interface of this computer, e.g. WiFi, is
     * in the same subnet as one of the robot's other ports, whitelist the interface wired to the
     * robot so that no data is sent through the other one.
     * @par Secure Connection
     * When Secure RDK connection is enabled on the robot, the robot only accepts programs that
     * present client credentials it has issued, and every message, including the robot states,
     * commands and Safety password, is authenticated and encrypted. In turn, this program only
     * accepts the robot that issued its credentials, so no other host can impersonate the robot. To
     * set up, export the client credentials from the robot (Elements > Settings > Remote mode),
     * copy the exported folder to this computer, and pass its path as [credentials_dir]. Keep the
     * folder private, as it holds a private key: anyone with a copy can connect to the robot.
     * Resetting the robot's credentials invalidates every exported copy.
     * @par Lite Instance
     * Creating multiple instances of rdk::Robot that connect to the same robot is allowed. However,
     * every additional instance brings extra overhead that can restrict the total number of
     * instances due to limited computation power and network bandwidth. To mitigate the performance
     * impact, it is recommended to create a lite instance of rdk::Robot if it only needs to send
     * one-shot requests, which are functions marked with the [Blocking] tag. A lite instance does
     * not receive robot states or system status, nor send motion commands. Because of that, a lite
     * instance cannot check locally whether the robot is operational before sending a request; the
     * robot itself rejects requests it cannot execute in its current state, and the rejection
     * reason is part of the thrown exception message. Like any instance, a lite instance sends a
     * heartbeat that identifies it to the robot. A lite instance that switches the control mode or
     * starts a primitive or plan becomes the commanding instance, see below, so it must stay alive
     * while the robot runs in that mode or executes that primitive or plan, otherwise the robot
     * stops. If the lite instance would not outlive that motion, make such requests from a
     * long-lived instance instead.
     * @par Multiple Instances
     * While one instance controls the robot in a direct (joint or Cartesian) control mode, the
     * robot rejects requests from other instances to enter a direct control mode, and ignores their
     * motion commands, until the controlling instance leaves the direct control mode or
     * disconnects. The robot also stops by itself once the instance commanding it disconnects, e.g.
     * when its program exits or crashes, even if other instances stay connected. The commanding
     * instance is the one that switched the robot to its current control mode or last started a
     * primitive or plan in it. A plan executed with [continue_exec] enabled keeps running.
     */
    Robot(const std::string& robot_sn,
        const std::vector<std::string>& network_interface_whitelist = {}, bool verbose = true,
        bool lite = false, const std::string& credentials_dir = "");
    virtual ~Robot();

    //========================================= ACCESSORS ==========================================
    /**
     * @brief [Non-blocking] Whether this rdk::Robot instance is a lite one.
     * @return True: is a lite instance; false: not a lite instance.
     */
    bool lite() const;

    /**
     * @brief [Non-blocking] Whether the connection with the robot is established.
     * @return True: connected; false: disconnected.
     */
    bool connected() const;

    /**
     * @brief [Non-blocking] General information about the robot.
     * @return Value copy of RobotInfo struct.
     */
    RobotInfo info() const;

    /**
     * @brief [Non-blocking] Current control mode of the robot.
     * @return Mode enum.
     */
    Mode mode() const;

    /**
     * @brief [Non-blocking] Current states data of the robot.
     * @return Value copy of RobotStates struct.
     */
    RobotStates states() const;

    /**
     * @brief [Non-blocking] Current actions data of the robot.
     * @return Value copy of RobotActions struct.
     */
    RobotActions actions() const;

    /**
     * @brief [Non-blocking] Whether the robot has come to a complete stop.
     * @return True: stopped; false: still moving.
     */
    bool stopped() const;

    /**
     * @brief [Non-blocking] Whether the robot is ready to be operated, which requires the
     * following conditions to be met: enabled, brakes fully released, in Auto (Remote) mode, and no
     * fault. The robot can be operated in both normal and reduced state, see reduced().
     * @return True: operational (operational_status() == READY or IN_REDUCED_STATE); false: not
     * operational.
     * @warning The robot won't execute any user command until it's ready to be operated.
     */
    bool operational() const;

    /**
     * @brief [Non-blocking] Current operational status of the robot.
     * @return OperationalStatus enum.
     */
    OperationalStatus operational_status() const;

    /**
     * @brief [Non-blocking] Whether the robot is busy. This includes any user commanded operations
     * that requires the robot to execute. For example, plans, primitives, Cartesian and joint
     * motions, etc.
     * @return True: busy; false: idle.
     * @warning Some exceptions exist for primitives, see ExecutePrimitive() for more details.
     */
    bool busy() const;

    /**
     * @brief [Non-blocking] Whether the robot is in fault state.
     * @return True: robot has fault; false: robot normal.
     * @note Entering fault state resets the control mode to Mode::IDLE and discards all commands
     * sent so far. After the fault is cleared, SwitchMode() must be called again before the robot
     * accepts new commands, see ClearFault().
     */
    bool fault() const;

    /**
     * @brief [Non-blocking] Whether the robot is in reduced state, or switching between normal and
     * reduced state in either direction.
     * @return True: in reduced state, or switching to or from it; false: otherwise.
     * @par Reduced state
     * The robot will enter reduced state if a) the safety input for reduced state goes low or b)
     * robot TCP passes through any safety plane. The safety limits are lowered in reduced state
     * compared to normal state. Specific values for the safety limits can be configured in Flexiv
     * Elements under Settings -> Safety Configuration, and read with Safety::current_limits().
     * Please refer to the robot user manual for more details about system reduced state.
     * @par Operating in reduced state
     * The robot stays operational in reduced state and accepts all user commands, see
     * operational(). This function returns true as soon as the robot starts switching from normal
     * to reduced state. The switch takes about 0.5 s, after which the robot enforces the reduced
     * safety limits. Motion primitives such as MoveJ, MoveL and MovePTP slow down to the reduced
     * joint and TCP velocity limits by themselves. In the joint and Cartesian control modes,
     * real-time and non-real-time alike, the robot follows the commands as they are: if they still
     * exceed the reduced safety limits once the switch is done, the robot stops with a fault. So as
     * soon as this function returns true, slow these commands down to within the reduced safety
     * limits. This function returns false again once the robot is back in normal state.
     */
    bool reduced() const;

    /**
     * @brief [Non-blocking] Whether the robot is in recovery state.
     * @return True: in recovery state; false: not in recovery state.
     * @note Use RunAutoRecovery() to execute automatic recovery operation.
     * @par Recovery state
     * The robot will enter recovery state if it needs to recover from joint position limit
     * violation (a critical system fault that requires a recovery operation, during which the
     * joints that moved outside the allowed position range will need to move very slowly back into
     * the allowed range). Please refer to the robot user manual for more details about system
     * recovery state.
     */
    bool recovery() const;

    /**
     * @brief [Non-blocking] Whether the emergency stop (E-stop) is released.
     * @return True: released; false: pressed.
     */
    bool estop_released() const;

    /**
     * @brief [Non-blocking] Whether the enabling button is pressed.
     * @return True: pressed; false: released.
     */
    bool enabling_button_pressed() const;

    /**
     * @brief [Non-blocking] Whether the timeliness failure limit has been reached within a
     * 1-second moving window.
     * @return True: reached limit; false: not reached limit.
     * @note The real-time (RT) streaming functions do not throw when this limit is reached, so an
     * application running a real-time control loop should poll this function in the loop and
     * decide how to react, e.g. stop the loop.
     * @see SetTimelinessFailureLimit().
     */
    bool reached_timeliness_failure_limit() const;

    /**
     * @brief [Non-blocking] Robot events stored since the last successful instantiation of this
     * class.
     * @return Event log as a vector of RobotEvent, with the first element being the
     * oldest event and the last element being the latest event.
     * @warning Events before the last successful instantiation of this class are not stored.
     * @note At most the latest 1000 events are kept, older ones are dropped. Each text field of an
     * event is limited to 1024 characters, with control characters replaced by spaces.
     */
    std::vector<RobotEvent> event_log() const;

    //======================================= SYSTEM CONTROL =======================================
    /**
     * @brief [Blocking] Enable the robot. If E-stop is released and there's no fault, the robot
     * will release brakes, and becomes operational a few seconds later.
     * @throw std::logic_error if the robot is not connected or E-stop is not released.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note This function blocks until the request is successfully delivered.
     */
    void Enable();

    /**
     * @brief [Blocking] Force robot brakes to engage or release during normal operation.
     * Restrictions apply, see warning.
     * @param[in] engage True: engage brakes; false: release brakes.
     * @throw std::logic_error if the connected robot is not a medical model or is moving.
     * @throw std::runtime_error if failed to engage/release the brakes.
     * @note This function blocks until the brakes are successfully engaged/released.
     * @warning This function is accessible only if a) the connected robot is a medical model AND
     * b) the robot is not moving.
     */
    void Brake(bool engage);

    /**
     * @brief [Blocking] Switch the robot to a new control mode and wait for the mode transition
     * to finish.
     * @param[in] mode Mode enum.
     * @throw std::invalid_argument if the requested mode is invalid or unlicensed.
     * @throw std::logic_error if robot is in an unknown control mode or is not operational.
     * @throw std::runtime_error if failed to transit the robot into the specified control mode
     * after several attempts.
     * @note This function blocks until the robot has successfully transited into the specified
     * control mode.
     * @warning If the robot is still moving when this function is called, it will automatically
     * stop before making the mode transition.
     * @warning A mode switch is rejected while the robot is in fault state, since the robot cannot
     * move until the fault is cleared. Call ClearFault() first.
     */
    void SwitchMode(Mode mode);

    /**
     * @brief [Blocking] Stop the robot and transit its control mode to IDLE.
     * @throw std::runtime_error if failed to stop the robot.
     * @note This function blocks until the robot comes to a complete stop.
     * @note This function does nothing if the robot is already in fault state, because entering
     * fault state stops the robot and resets its control mode to IDLE by itself.
     */
    void Stop();

    /**
     * @brief [Blocking] Try to clear minor or critical fault for the robot without a power cycle.
     * @param[in] timeout_sec Maximum time in seconds to wait for the fault to be successfully
     * cleared. Normally, a minor fault should take no more than 3 seconds to clear, and a critical
     * fault should take no more than 30 seconds to clear.
     * @return True: successfully cleared fault; false: failed to clear fault.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note This function blocks until the fault is successfully cleared or [timeout_sec] has
     * elapsed.
     * @note The robot stays in Mode::IDLE after the fault is cleared, because entering fault state
     * has reset the control mode. Call SwitchMode() to re-arm the robot.
     * @warning Clearing a critical fault through this function without a power cycle requires a
     * dedicated device, which may not be installed in older robot models.
     */
    bool ClearFault(unsigned int timeout_sec = 30);

    /**
     * @brief [Blocking] Run automatic recovery to bring joints that are outside the allowed
     * position range back into allowed range.
     * @throw std::runtime_error if failed to enter automatic recovery mode.
     * @note Refer to user manual for more details.
     * @note This function blocks until the automatic recovery process is finished.
     * @warning A reboot is required after the automatic recovery process is finished.
     * @see recovery().
     */
    void RunAutoRecovery();

    /**
     * @brief [Blocking] Set values to global variables that already exist in the robot.
     * @param[in] global_vars A map of {global_var_name, global_var_value(s)}. Use int 1 and 0 to
     * represent booleans. For example, {{"camera_offset", {0.1, -0.2, 0.3}}, {"start_plan", 1}}.
     * @throw std::length_error if [global_vars] is empty or too long to transmit in one request.
     * @throw std::invalid_argument if any of the specified global variables does not exist.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note This function blocks until the global variables are successfully set.
     * @warning The specified global variables need to be created first using Flexiv Elements.
     * @deprecated Use flexiv::rdk::GlobalVars::Update() instead, which additionally supports
     * creating and removing global variables.
     * @see global_variables().
     */
    [[deprecated("Use flexiv::rdk::GlobalVars::Update() instead")]] void SetGlobalVariables(
        const std::map<std::string, FlexivDataTypes>& global_vars);

    /**
     * @brief [Blocking] Existing global variables and their current values.
     * @return A map of {global_var_name, global_var_value(s)}. Booleans are represented by int 1
     * and 0. For example, {{"camera_offset", {0.1, -0.2, 0.3}}, {"start_plan", 1}}.
     * @throw std::runtime_error if failed to get a reply from the connected robot.
     * @note This function blocks until a reply is received.
     * @deprecated Use flexiv::rdk::GlobalVars::values() instead.
     * @see SetGlobalVariables().
     */
    [[deprecated(
        "Use flexiv::rdk::GlobalVars::values() instead")]] std::map<std::string, FlexivDataTypes>
    global_variables() const;

    /**
     * @brief [Blocking] Lock/unlock external axes (if any) during primitive execution, direct
     * joint control, and direct Cartesian control modes.
     * @param[in] toggle True: the external axes are locked and will not move; false: the external
     * axes are not locked and will move. By default, the external axes are locked.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note Applicable control modes: IDLE.
     * @note This function blocks until the request is successfully delivered.
     */
    void LockExternalAxes(bool toggle);

    /**
     * @brief [Blocking] Sync/unsync the robot TCP's motion with the movement of the positioner (if
     * any) during primitive execution.
     * @param[in] toggle True: the motion sync is on; false: motion sync is off. By default, the
     * motion sync is off.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note Only applicable to certain primitives that support motion sync with the positioner.
     * @note This function blocks until the request is successfully delivered.
     */
    void SyncWithPositioner(bool toggle);

    /**
     * @brief [Non-blocking] Set the maximum tolerable percentage of real-time commands that arrived
     * the robot too late within a 1-second moving window. This only applies to the real-time
     * control modes. When this limit is reached, functions marked as "Real-time (RT)" print a
     * warning (if verbose is enabled) but do NOT throw. Poll reached_timeliness_failure_limit() to
     * detect this condition.
     * @param[in] percentage Percentage limit, default to 2%. Valid range: [0, 100].
     * @throw std::invalid_argument if [percentage] is outside the valid range.
     * @see reached_timeliness_failure_limit().
     */
    void SetTimelinessFailureLimit(double percentage = 2.0);

    //======================================= PLAN EXECUTION =======================================
    /**
     * @brief [Blocking] Execute a plan by specifying its index.
     * @param[in] index Index of the plan to execute, can be obtained via plan_list().
     * @param[in] continue_exec Whether to continue executing the plan when the RDK program is
     * closed or the connection is lost. This does not apply to faults: entering fault state always
     * resets the control mode to Mode::IDLE, see fault().
     * @param[in] block_until_started Whether to wait for the commanded plan to finish loading
     * and start execution before the function returns. Depending on the amount of computation
     * needed to get the plan ready, the loading process typically takes no more than 200 ms.
     * @throw std::invalid_argument if [index] is outside the valid range.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if failed to deliver the request to the connected robot or the
     * robot is not operational.
     * @note Applicable control modes: NRT_PLAN_EXECUTION.
     * @note This function blocks until the request is successfully delivered if
     * [block_until_started] is disabled, or until the plan has started execution if
     * [block_until_started] is enabled.
     * @note busy() can be used to check if the plan has finished.
     */
    void ExecutePlan(
        unsigned int index, bool continue_exec = false, bool block_until_started = true);

    /**
     * @brief [Blocking] Execute a plan by specifying its name.
     * @param[in] name Name of the plan to execute, can be obtained via plan_list().
     * @param[in] continue_exec Whether to continue executing the plan when the RDK program is
     * closed or the connection is lost. This does not apply to faults: entering fault state always
     * resets the control mode to Mode::IDLE, see fault().
     * @param[in] block_until_started Whether to wait for the commanded plan to finish loading
     * and start execution before the function returns. Depending on the amount of computation
     * needed to get the plan ready, the loading process typically takes no more than 200 ms.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if failed to deliver the request to the connected robot or the
     * robot is not operational.
     * @note Applicable control modes: NRT_PLAN_EXECUTION.
     * @note This function blocks until the request is successfully delivered if
     * [block_until_started] is disabled, or until the plan has started execution if
     * [block_until_started] is enabled.
     * @note busy() can be used to check if the plan has finished.
     */
    void ExecutePlan(
        const std::string& name, bool continue_exec = false, bool block_until_started = true);

    /**
     * @brief [Blocking] Pause or resume the execution of the current plan.
     * @param[in] toggle True: pause plan; false: resume plan.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note Applicable control modes: NRT_PLAN_EXECUTION.
     * @note This function blocks until the request is successfully delivered.
     * @warning Internal plans (not created by user) cannot be resumed due to safety concerns.
     */
    void PausePlan(bool toggle);

    /**
     * @brief [Blocking] Stop the execution of the current plan.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note Applicable control modes: NRT_PLAN_EXECUTION.
     * @note This function blocks until the request is successfully delivered.
     */
    void StopPlan();

    /**
     * @brief [Blocking] A list of all available plans.
     * @return Available plans as a string list.
     * @throw std::runtime_error if failed to get a reply from the connected robot.
     * @note This function blocks until a reply is received.
     */
    std::vector<std::string> plan_list() const;

    /**
     * @brief [Blocking] Detailed information about the executing plan. Contains plan name,
     * primitive name, node name, node path, node path time period, etc.
     * @return PlanInfo value copy.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if failed to get a reply from the connected robot.
     * @note Applicable control modes: NRT_PLAN_EXECUTION.
     * @note This function blocks until a reply is received.
     */
    PlanInfo plan_info() const;

    /**
     * @brief [Blocking] Enable or disable the breakpoint mode during plan execution. When enabled,
     * the executing plan will pause at the pre-defined breakpoints. Use StepBreakpoint() to
     * continue the execution and pause at the next breakpoint.
     * @param[in] is_enabled True: enable; false: disable. By default, breakpoint mode is disabled.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note Applicable control modes: NRT_PLAN_EXECUTION.
     * @note This function blocks until the request is successfully delivered.
     */
    void SetBreakpointMode(bool is_enabled);

    /**
     * @brief [Blocking] If breakpoint mode is enabled, step to the next breakpoint. The plan
     * execution will continue and pause at the next breakpoint.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note Applicable control modes: NRT_PLAN_EXECUTION.
     * @note This function blocks until the request is successfully delivered.
     * @note Use PlanInfo::waiting_for_step to check if the plan is waiting for user signal to step
     * the breakpoint.
     */
    void StepBreakpoint();

    /**
     * @brief [Blocking] Set overall velocity scale of robot motions during plan and primitive
     * execution.
     * @param[in] velocity_scale Percentage scale to adjust the overall velocity of robot motions.
     * Valid range: [0, 100]. Setting to 100 means to move with 100% of specified motion velocity,
     * and 0 means not moving at all.
     * @throw std::invalid_argument if [velocity_scale] is outside the valid range.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note Applicable control modes: NRT_PLAN_EXECUTION, NRT_PRIMITIVE_EXECUTION.
     * @note This function blocks until the request is successfully delivered.
     */
    void SetVelocityScale(unsigned int velocity_scale);

    //==================================== PRIMITIVE EXECUTION =====================================
    /**
     * @brief [Blocking] Execute a primitive by specifying its name and parameters, which can be
     * found in the [Flexiv Primitives documentation](https://www.flexiv.com/primitives/).
     * @param[in] primitive_name Primitive name. For example, "Home", "MoveL", "ZeroFTSensor", etc.
     * @param[in] input_params A map of {input_parameter_name, input_parameter_value(s)} specifying
     * basic and advanced parameters of the primitive. Use int 1 and 0 to represent booleans. E.g.
     * {{"target", rdk::Coord({0.65, -0.3, 0.2}, {180, 0, 180}, {"WORLD", "WORLD_ORIGIN"})}, {"vel",
     * 0.6}, {"zoneRadius", "Z50"}}.
     * @param[in] block_until_started Whether to wait for the commanded primitive to finish loading
     * and start execution before the function returns. Depending on the amount of computation
     * needed to get the primitive ready, the loading process typically takes no more than 200 ms.
     * @throw std::length_error if [input_params] is too long to transmit in one request.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if failed to deliver the request to the connected robot or the
     * robot is not operational.
     * @note Applicable control modes: NRT_PRIMITIVE_EXECUTION.
     * @note This function blocks until the request is successfully delivered if
     * [block_until_started] is disabled, or until the primitive has started execution if
     * [block_until_started] is enabled. After this function returns, the primitive will still be
     * running, thus the users need to implement their own blocking after calling this function. See
     * examples for reference.
     * @warning The primitive input parameters may not use SI units, please refer to the Flexiv
     * Primitives documentation for exact unit definition.
     * @warning Most primitives won't exit by themselves and require users to explicitly trigger
     * transitions based on specific primitive states. In such case, busy() will stay true even if
     * it seems everything is done for that primitive.
     */
    void ExecutePrimitive(const std::string& primitive_name,
        const std::map<std::string, FlexivDataTypes>& input_params,
        bool block_until_started = true);

    /**
     * @brief [Blocking] Names and values of the executing primitive's state parameters.
     * @return A map of {pt_state_name, pt_state_value(s)}. Booleans are represented by int 1
     * and 0. E.g. {{"reachedTarget", 1}, {"timePeriod", 5.6}, {"forceOffset", {0.1, 0.2, -1.3}}}.
     * @throw std::runtime_error if failed to get a reply from the connected robot.
     * @note This function blocks until a reply is received.
     */
    std::map<std::string, FlexivDataTypes> primitive_states() const;

    //==================================== DIRECT JOINT CONTROL ====================================
    /**
     * @brief [Non-blocking] Continuously stream joint torque commands to the robot.
     * @param[in] torques Target joint torques: \f$ \tau_d \in \mathbb{R}^{n \times 1} \f$.
     * Unit: \f$ [Nm] \f$.
     * @param[in] enable_gravity_comp Enable/disable robot gravity compensation.
     * @param[in] enable_soft_limits Enable/disable soft limits to keep the joints from moving
     * outside allowed position range, which will trigger a safety fault that requires recovery
     * operation.
     * @param[in] friction_comp_scale Percentage of joint friction to be compensated. Valid range:
     * [0, 100]. Setting to 100 means to compensate all joint friction, and 0 means no friction
     * compensation at all. Under-compensation increases natural damping of the joints, which can be
     * useful in some cases, e.g. zero-torque floating.
     * @throw std::invalid_argument if size of any input vector does not match robot DoF, or
     * [torques] contains any NaN, infinite, or out-of-float-range value, or
     * [friction_comp_scale] is outside the valid range.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if the robot is not operational.
     * @note Applicable control modes: RT_JOINT_TORQUE.
     * @note Real-time (RT).
     * @note To control the external axes with position commands instead of torque commands, use
     * the other overload.
     * @warning Always stream smooth and continuous commands to avoid sudden movements.
     */
    void StreamJointTorque(const std::vector<double>& torques, bool enable_gravity_comp = true,
        bool enable_soft_limits = true, double friction_comp_scale = 100.0);

    /**
     * @brief [Non-blocking] Continuously stream joint torque commands to the robot manipulator and
     * joint position commands to the external axes.
     * @param[in] torques Target joint torques: \f$ \tau_d \in \mathbb{R}^{n \times 1} \f$. The
     * values for the external axes are ignored. Unit: \f$ [Nm] \f$.
     * @param[in] ext_axes_cmd Target joint positions, velocities, and accelerations of the
     * external axes.
     * @param[in] enable_gravity_comp Enable/disable gravity compensation of the robot manipulator.
     * The external axes are always gravity compensated.
     * @param[in] enable_soft_limits Enable/disable soft limits to keep the joints of the robot
     * manipulator from moving outside allowed position range, which will trigger a safety fault
     * that requires recovery operation.
     * @param[in] friction_comp_scale Percentage of joint friction to be compensated. Valid range:
     * [0, 100]. Setting to 100 means to compensate all joint friction, and 0 means no friction
     * compensation at all.
     * @throw std::invalid_argument if the robot has no external axes, or size of [torques] does not
     * match robot DoF, or size of [ext_axes_cmd.q_d] does not match external axes DoF, or size of
     * [ext_axes_cmd.dq_d] or [ext_axes_cmd.ddq_d] is neither 0 nor external axes DoF, or any input
     * vector contains NaN, infinite, or out-of-float-range value, or [friction_comp_scale] is
     * outside the valid range.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if the robot is not operational.
     * @note Applicable control modes: RT_JOINT_TORQUE.
     * @note Real-time (RT).
     * @note The external axes will not move if they are locked, see LockExternalAxes().
     * @note Unlike the other overload, where all joints track torque commands, here only the robot
     * manipulator joints do, while the external axes track position commands.
     * @warning Always stream smooth and continuous commands to avoid sudden movements.
     */
    void StreamJointTorque(const std::vector<double>& torques, const RtExtAxesCmd& ext_axes_cmd,
        bool enable_gravity_comp = true, bool enable_soft_limits = true,
        double friction_comp_scale = 100.0);

    /**
     * @brief [Non-blocking] Continuously stream joint position, velocity, and acceleration commands
     * to the robot. The commands are tracked by either the joint impedance controller or the joint
     * position controller, depending on the control mode.
     * @param[in] positions Target joint positions: \f$ q_d \in \mathbb{R}^{n \times 1} \f$. Unit:
     * \f$ [rad] \f$.
     * @param[in] velocities Target joint velocities: \f$ \dot{q}_d \in \mathbb{R}^{n \times 1}
     * \f$. Unit: \f$ [rad/s] \f$.
     * @param[in] accelerations Target joint accelerations: \f$ \ddot{q}_d \in \mathbb{R}^{n \times
     * 1} \f$. Unit: \f$ [rad/s^2] \f$.
     * @throw std::invalid_argument if size of any input vector does not match robot DoF, or any
     * input vector contains NaN, infinite, or out-of-float-range value.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if the robot is not operational.
     * @note Applicable control modes: RT_JOINT_IMPEDANCE, RT_JOINT_POSITION.
     * @note Real-time (RT).
     * @warning Always stream smooth and continuous commands to avoid sudden movements.
     * @see SetJointImpedance().
     */
    void StreamJointPosition(const std::vector<double>& positions,
        const std::vector<double>& velocities, const std::vector<double>& accelerations);

    /**
     * @brief [Non-blocking] Discretely send joint position and velocity commands to the robot. The
     * robot's internal motion generator will smoothen the discrete commands, which are tracked by
     * either the joint impedance controller or the joint position controller, depending on the
     * control mode.
     * @param[in] positions Target joint positions: \f$ q_d \in \mathbb{R}^{n \times 1} \f$. Unit:
     * \f$ [rad] \f$.
     * @param[in] velocities Target joint velocities: \f$ \dot{q}_d \in \mathbb{R}^{n \times 1}
     * \f$. Each joint will maintain this amount of velocity when it reaches the target position.
     * Unit: \f$ [rad/s] \f$.
     * @param[in] max_vel Maximum joint velocities for the planned trajectory: \f$ \dot{q}_{max} \in
     * \mathbb{R}^{n \times 1} \f$. Unit: \f$ [rad/s] \f$.
     * @param[in] max_acc Maximum joint accelerations for the planned trajectory: \f$ \ddot{q}_{max}
     * \in \mathbb{R}^{n \times 1} \f$. Unit: \f$ [rad/s^2] \f$.
     * @throw std::invalid_argument if size of any input vector does not match robot DoF, or
     * [max_vel] or [max_acc] contains any non-positive value, or any input vector contains NaN,
     * infinite, or out-of-float-range value.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if the robot is not operational.
     * @note Applicable control modes: NRT_JOINT_IMPEDANCE, NRT_JOINT_POSITION.
     * @warning Calling this function a second time while the motion from the previous call is still
     * ongoing will trigger an online re-planning of the joint trajectory, such that the previous
     * command is aborted and the new command starts to execute.
     * @see SetJointImpedance().
     */
    void SendJointPosition(const std::vector<double>& positions,
        const std::vector<double>& velocities, const std::vector<double>& max_vel,
        const std::vector<double>& max_acc);

    /**
     * @brief [Blocking] Set impedance properties of the robot's joint motion controller used in
     * the joint impedance control modes.
     * @param[in] K_q Joint motion stiffness: \f$ K_q \in \mathbb{R}^{n \times 1} \f$.
     * Setting motion stiffness of a joint axis to 0 will make this axis free-floating. Valid range:
     * [0, RobotInfo::K_q_nom]. Unit: \f$ [Nm/rad] \f$.
     * @param[in] Z_q Joint motion damping ratio: \f$ Z_q \in \mathbb{R}^{n \times 1} \f$.
     * Valid range: [0.3, 0.8]. The default value 0.7 will be used if left empty.
     * @throw std::invalid_argument if [K_q] or [Z_q] contains any value outside the valid range or
     * size of any input vector does not match robot DoF.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note Applicable control modes: RT_JOINT_IMPEDANCE, NRT_JOINT_IMPEDANCE.
     * @note This function blocks until the request is successfully delivered.
     * @note The values of the external axes, if any, are not used, but still checked: their
     * RobotInfo::K_q_nom is infinite, so any stiffness that is not negative or NaN is accepted for
     * them, infinity included, and [Z_q] must be within its valid range.
     * @warning Changing damping ratio [Z_q] to a non-nominal value may lead to performance and
     * stability issues, please use with caution.
     * @warning [K_q] and [Z_q] are reset to their nominal values every time the robot enters an
     * applicable control mode.
     */
    void SetJointImpedance(const std::vector<double>& K_q, const std::vector<double>& Z_q = {});

    /**
     * @brief [Blocking] Set maximum contact torques for the robot's joint motion controller used in
     * the joint impedance control modes. The controller will regulate its output to maintain
     * contact torques with the environment under the set values.
     * @param[in] max_torques Maximum contact torques: \f$ tau_q \in \mathbb{R}^{n \times 1} \f$.
     * Valid range: [0, RobotInfo::tau_max]. Unit: \f$ [Nm] \f$.
     * @throw std::invalid_argument if [max_torques] contains any value outside the valid range or
     * its size does not match robot DoF.
     * @throw std::logic_error if robot is not in an applicable control mode.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note Applicable control modes: RT_JOINT_IMPEDANCE, NRT_JOINT_IMPEDANCE.
     * @note This function blocks until the request is successfully delivered.
     * @warning The maximum contact torques are reset to RobotInfo::tau_max every time the robot
     * enters an applicable control mode.
     */
    void SetMaxContactTorque(const std::vector<double>& max_torques);

    /**
     * @brief [Blocking] Set inertia shaping scales for the robot's joint motion controller used in
     * the joint impedance control modes.
     * @param[in] inertia_scales Inertia shaping scales: \f$ \sigma_q \in \mathbb{R}^{n \times 1}
     * \f$. Valid range: [0.75, 1.0]. The nominal (safe) value is 1.0, which means no shaping.
     * @throw std::invalid_argument if [inertia_scales] contains any value outside the valid range
     * or its size does not match robot DoF.
     * @throw std::logic_error if robot is not in an applicable control mode.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note Applicable control modes: RT_JOINT_IMPEDANCE, NRT_JOINT_IMPEDANCE.
     * @note This function blocks until the request is successfully delivered.
     * @warning The inertia shaping scales are reset to 1.0, i.e. no shaping, every time the robot
     * enters an applicable control mode.
     * @par Joint inertia shaping
     * In joint impedance control modes, it is possible to shape down the natural inertia of the
     * joints to make them behave as if they are lighter. The parameter [inertia_scales] sets the
     * scale of shaped/natural inertia for each joint. Smaller scale corresponds to lighter inertia.
     */
    void SetJointInertiaScale(const std::vector<double>& inertia_scales);

    //================================== DIRECT CARTESIAN CONTROL ==================================
    /**
     * @brief [Non-blocking] Continuously stream Cartesian motion and/or force commands for the
     * robot to track using its unified motion-force controller, which allows doing force control in
     * zero or more Cartesian axes and motion control in the rest axes.
     * @param[in] pose Target TCP pose in world frame: \f$ {^{O}T_{TCP}}_{d} \in \mathbb{R}^{7
     * \times 1} \f$. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ position and \f$ \mathbb{R}^{4
     * \times 1} \f$ quaternion: \f$ [x, y, z, q_w, q_x, q_y, q_z]^T \f$. Unit: \f$ [m]:[] \f$.
     * @param[in] wrench Target TCP wrench (force and moment) along the axes of the force control
     * frame (configured by SetForceControlFrame()): \f$ ^{ctrl}F_d \in \mathbb{R}^{6 \times 1}
     * \f$. The robot tracks it along the force-controlled axes (configured by
     * SetForceControlAxis()) using an explicit force controller, and ignores it along the
     * motion-controlled axes. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ force and \f$
     * \mathbb{R}^{3 \times 1} \f$ moment: \f$ [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$. Unit: \f$
     * [N]:[Nm] \f$.
     * @param[in] velocity Target TCP velocity (linear and angular) in world frame: \f$
     * ^{0}\dot{x}_d \in \mathbb{R}^{6 \times 1} \f$. Providing properly calculated target velocity
     * can improve the robot's overall tracking performance at the cost of reduced robustness.
     * Leaving this input 0 can maximize robustness at the cost of reduced tracking performance.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ linear and \f$ \mathbb{R}^{3 \times 1} \f$
     * angular velocity. Unit: \f$ [m/s]:[rad/s] \f$.
     * @param[in] acceleration Target TCP acceleration (linear and angular) in world frame: \f$
     * ^{0}\ddot{x}_d \in \mathbb{R}^{6 \times 1} \f$. Feeding forward target acceleration can
     * improve the robot's tracking performance for highly dynamic motions, but it's also okay to
     * leave this input 0. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ linear and \f$
     * \mathbb{R}^{3 \times 1} \f$ angular acceleration. Unit: \f$ [m/s^2]:[rad/s^2] \f$.
     * @throw std::invalid_argument if any input contains NaN, infinite, or out-of-float-range
     * value, or the quaternion of [pose] is (close to) zero. The quaternion is normalized before
     * being sent.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if the robot is not operational.
     * @note Applicable control modes: RT_CARTESIAN_MOTION_FORCE.
     * @note Real-time (RT).
     * @warning Always stream smooth and continuous motion commands to avoid sudden movements. The
     * force commands don't need to be continuous.
     * @warning Same as Flexiv Elements, the target wrench is expressed as wrench sensed at TCP
     * instead of wrench exerted by TCP. E.g. commanding f_z = +5 N will make the end-effector move
     * towards -Z direction of the force control frame, so that upon contact, the sensed force will
     * be +5 N.
     * @par How to achieve pure motion control?
     * Use SetForceControlAxis() to disable force control for all Cartesian axes to achieve pure
     * motion control. This function does pure motion control by default.
     * @par How to achieve pure force control?
     * Use SetForceControlAxis() to enable force control for all Cartesian axes to achieve pure
     * force control, active or passive.
     * @par How to achieve unified motion-force control?
     * Use SetForceControlAxis() to enable force control for one or more Cartesian axes and leave
     * the rest axes motion-controlled, then provide target pose for the motion-controlled axes and
     * target wrench for the force-controlled axes.
     * @see SetCartesianImpedance(), SetMaxContactWrench(), SetNullSpacePosture(),
     * SetForceControlAxis(), SetForceControlFrame(), SetPassiveForceControl().
     */
    void StreamCartesianMotionForce(const std::array<double, kPoseSize>& pose,
        const std::array<double, kCartDoF>& wrench = {},
        const std::array<double, kCartDoF>& velocity = {},
        const std::array<double, kCartDoF>& acceleration = {});

    /**
     * @brief [Non-blocking] Discretely send Cartesian motion and/or force commands for the robot to
     * track using its unified motion-force controller, which allows doing force control in zero or
     * more Cartesian axes and motion control in the rest axes. The robot's internal motion
     * generator will smoothen the discrete commands.
     * @param[in] pose Target TCP pose in world frame: \f$ {^{O}T_{TCP}}_{d} \in \mathbb{R}^{7
     * \times 1} \f$. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ position and \f$ \mathbb{R}^{4
     * \times 1} \f$ quaternion: \f$ [x, y, z, q_w, q_x, q_y, q_z]^T \f$. Unit: \f$ [m]:[] \f$.
     * @param[in] wrench Target TCP wrench (force and moment) along the axes of the force control
     * frame (configured by SetForceControlFrame()): \f$ ^{ctrl}F_d \in \mathbb{R}^{6 \times 1}
     * \f$. The robot tracks it along the force-controlled axes (configured by
     * SetForceControlAxis()) using an explicit force controller, and ignores it along the
     * motion-controlled axes. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ force and \f$
     * \mathbb{R}^{3 \times 1} \f$ moment: \f$ [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$. Unit: \f$
     * [N]:[Nm] \f$.
     * @param[in] velocity Target TCP velocity (linear and angular) in world frame when reaching the
     * target pose specified above: \f$ ^{0}\dot{x}_d \in \mathbb{R}^{6 \times 1} \f$. Providing
     * properly calculated target velocity can improve the robot's overall tracking performance at
     * the cost of reduced robustness. Leaving this input 0 can maximize robustness at the cost of
     * reduced tracking performance. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ linear and \f$
     * \mathbb{R}^{3 \times 1} \f$ angular velocity. Unit: \f$ [m/s]:[rad/s] \f$.
     * @param[in] max_linear_vel Maximum Cartesian linear velocity when moving to the target pose.
     * A safe value is provided as default. Unit: \f$ [m/s] \f$.
     * @param[in] max_angular_vel Maximum Cartesian angular velocity when moving to the target
     * pose. A safe value is provided as default. Unit: \f$ [rad/s] \f$.
     * @param[in] max_linear_acc Maximum Cartesian linear acceleration when moving to the target
     * pose. A safe value is provided as default. Unit: \f$ [m/s^2] \f$.
     * @param[in] max_angular_acc Maximum Cartesian angular acceleration when moving to the target
     * pose. A safe value is provided as default. Unit: \f$ [rad/s^2] \f$.
     * @throw std::invalid_argument if any of the last 4 input parameters is not positive, or any
     * input contains NaN, infinite, or out-of-float-range value, or the quaternion of [pose] is
     * (close to) zero. The quaternion is normalized before being sent.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if the robot is not operational.
     * @note Applicable control modes: NRT_CARTESIAN_MOTION_FORCE, NRT_SUPER_PRIMITIVE.
     * @warning Same as Flexiv Elements, the target wrench is expressed as wrench sensed at TCP
     * instead of wrench exerted by TCP. E.g. commanding f_z = +5 N will make the end-effector move
     * towards -Z direction of the force control frame, so that upon contact, the sensed force will
     * be +5 N.
     * @par How to achieve pure motion control?
     * Use SetForceControlAxis() to disable force control for all Cartesian axes to achieve pure
     * motion control. This function does pure motion control by default.
     * @par How to achieve pure force control?
     * Use SetForceControlAxis() to enable force control for all Cartesian axes to achieve pure
     * force control, active or passive.
     * @par How to achieve unified motion-force control?
     * Use SetForceControlAxis() to enable force control for one or more Cartesian axes and leave
     * the rest axes motion-controlled, then provide target pose for the motion-controlled axes and
     * target wrench for the force-controlled axes.
     * @see SetCartesianImpedance(), SetMaxContactWrench(), SetNullSpacePosture(),
     * SetForceControlAxis(), SetForceControlFrame(), SetPassiveForceControl(),
     * SendMultiCartesianMotionForce().
     */
    void SendCartesianMotionForce(const std::array<double, kPoseSize>& pose,
        const std::array<double, kCartDoF>& wrench = {},
        const std::array<double, kCartDoF>& velocity = {}, double max_linear_vel = 0.5,
        double max_angular_vel = 1.0, double max_linear_acc = 2.0, double max_angular_acc = 5.0);

    /**
     * @brief [Non-blocking] Discretely send Cartesian multi-waypoint motion and/or force commands
     * for the robot to track using non-real-time super primitives. The robot will execute the
     * provided waypoints sequentially using onboard motion generation.
     * @param[in] cart_cmds Non-real-time Cartesian motion/force commands for each waypoint,
     * including optional per-waypoint duration. Each element uses NrtCartesianCmd.
     * @param[in] joint_pos Sequence of target joint positions [rad] for each waypoint. Each element
     * must contain RobotInfo::DoF values, i.e. the full system degrees of freedom including the
     * manipulator and any external axes. Size must match [cart_cmds].
     * @throw std::invalid_argument if [cart_cmds] is empty, if [joint_pos] is empty, if
     * [cart_cmds] and [joint_pos] do not contain the same number of waypoints, if any waypoint's
     * max velocity/acceleration parameters is not positive, if any waypoint's duration is
     * negative, if any joint position vector size is not equal to RobotInfo::DoF, or if any input
     * contains NaN, infinite, or out-of-float-range value, or a (close to) zero quaternion. The
     * quaternions are normalized before being sent.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if the robot is not operational.
     * @note Applicable control modes: NRT_SUPER_PRIMITIVE.
     * @warning Same as Flexiv Elements, the target wrench is expressed as wrench sensed at TCP
     * instead of wrench exerted by TCP. E.g. commanding f_z = +5 N will make the end-effector move
     * towards -Z direction of the force control frame, so that upon contact, the sensed force will
     * be +5 N.
     * @par How to achieve pure motion control?
     * Use SetForceControlAxis() to disable force control for all Cartesian axes to achieve pure
     * motion control. This function does pure motion control by default.
     * @par How to achieve pure force control?
     * Use SetForceControlAxis() to enable force control for all Cartesian axes to achieve pure
     * force control. NRT_SUPER_PRIMITIVE always uses active force control.
     * @par How to achieve unified motion-force control?
     * Use SetForceControlAxis() to enable force control for one or more Cartesian axes and leave
     * the rest axes motion-controlled, then provide target pose for the motion-controlled axes and
     * target wrench for the force-controlled axes.
     * @see SetCartesianImpedance(), SetMaxContactWrench(), SetNullSpacePosture(),
     * SetForceControlAxis(), SetForceControlFrame(), SendCartesianMotionForce().
     */
    void SendMultiCartesianMotionForce(const std::vector<NrtCartesianCmd>& cart_cmds,
        const std::vector<std::vector<double>>& joint_pos);

    /**
     * @brief [Blocking] Set impedance properties of the robot's Cartesian motion controller
     * used in the Cartesian motion-force control modes.
     * @param[in] K_x Cartesian motion stiffness: \f$ K_x \in \mathbb{R}^{6 \times 1} \f$.
     * Setting motion stiffness of a motion-controlled Cartesian axis to 0 will make this axis
     * free-floating. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ linear stiffness and \f$
     * \mathbb{R}^{3 \times 1} \f$ angular stiffness: \f$ [k_x, k_y, k_z, k_{Rx}, k_{Ry}, k_{Rz}]^T
     * \f$, along the axes of the force control frame, see SetForceControlFrame().
     * Valid range: [0, RobotInfo::K_x_nom]. Unit: \f$ [N/m]:[Nm/rad] \f$.
     * @param[in] Z_x Cartesian motion damping ratio: \f$ Z_x \in \mathbb{R}^{6 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ linear damping ratio and \f$ \mathbb{R}^{3 \times
     * 1} \f$ angular damping ratio: \f$ [\zeta_x, \zeta_y, \zeta_z, \zeta_{Rx}, \zeta_{Ry},
     * \zeta_{Rz}]^T \f$, along the axes of the force control frame. Valid range: [0.3, 0.8]. The
     * nominal (safe) value is provided as default.
     * @throw std::invalid_argument if [K_x] or [Z_x] contains any value outside the valid range.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note Applicable control modes: RT_CARTESIAN_MOTION_FORCE, NRT_CARTESIAN_MOTION_FORCE,
     * NRT_SUPER_PRIMITIVE.
     * @note This function blocks until the request is successfully delivered.
     * @warning Changing damping ratio [Z_x] to a non-nominal value may lead to performance and
     * stability issues, please use with caution.
     * @warning [K_x] and [Z_x] are reset to their nominal values every time the robot enters an
     * applicable control mode.
     */
    void SetCartesianImpedance(const std::array<double, kCartDoF>& K_x,
        const std::array<double, kCartDoF>& Z_x = {0.7, 0.7, 0.7, 0.7, 0.7, 0.7});

    /**
     * @brief [Blocking] Set maximum contact wrench for the motion control part of the Cartesian
     * motion-force control modes. The controller will regulate its output to maintain contact
     * wrench (force and moment) with the environment under the set values.
     * @param[in] max_wrench Maximum contact wrench (force and moment): \f$ F_{max} \in
     * \mathbb{R}^{6 \times 1} \f$. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ maximum force and
     * \f$ \mathbb{R}^{3 \times 1} \f$ maximum moment: \f$ [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$.
     * Unit: \f$ [N]:[Nm] \f$.
     * @throw std::invalid_argument if [max_wrench] contains any negative value.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note The maximum contact wrench regulation only applies to the motion control part.
     * @note Applicable control modes: RT_CARTESIAN_MOTION_FORCE, NRT_CARTESIAN_MOTION_FORCE,
     * NRT_SUPER_PRIMITIVE.
     * @note This function blocks until the request is successfully delivered.
     * @warning The maximum contact wrench regulation cannot be enabled if any of the rotational
     * Cartesian axes is enabled for moment control.
     * @warning The maximum contact wrench regulation is disabled again every time the robot enters
     * an applicable control mode.
     */
    void SetMaxContactWrench(const std::array<double, kCartDoF>& max_wrench);

    /**
     * @brief [Blocking] Set reference joint positions for the null-space posture control module
     * used in the Cartesian motion-force control modes.
     * @param[in] ref_positions Reference joint positions for the null-space posture control:
     * \f$ q_{ns} \in \mathbb{R}^{n \times 1} \f$. Valid range: [RobotInfo::q_min,
     * RobotInfo::q_max]. Unit: \f$ [rad] \f$.
     * @throw std::invalid_argument if [ref_positions] contains any value outside the valid
     * range or its size does not match robot DoF.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note Applicable control modes: RT_CARTESIAN_MOTION_FORCE, NRT_CARTESIAN_MOTION_FORCE,
     * NRT_SUPER_PRIMITIVE.
     * @note This function blocks until the request is successfully delivered.
     * @warning The reference joint positions are reset to the robot's current joint positions every
     * time the robot enters an applicable control mode.
     * @par Null-space posture control
     * Similar to human arm, a robotic arm with redundant joint-space degree(s) of freedom (DoF > 6)
     * can change its overall posture without affecting the ongoing primary task. This is achieved
     * through a technique called "null-space control". After the reference joint positions of a
     * desired robot posture are set using this function, the robot's null-space control module will
     * try to pull the arm as close to this posture as possible without affecting the primary
     * Cartesian motion-force control task.
     */
    void SetNullSpacePosture(const std::vector<double>& ref_positions);

    /**
     * @brief [Blocking] Set weights of the three optimization objectives while computing the
     * robot's null-space posture. Change the weights to optimize robot performance for different
     * use cases.
     * @param[in] linear_manipulability Increase this weight to improve the robot's capability to
     * translate freely in Cartesian space, i.e. a broader range of potential translation movements.
     * Valid range: [0.0, 1.0].
     * @param[in] angular_manipulability Increase this weight to improve the robot's capability to
     * rotate freely in Cartesian space, i.e. a broader range of potential rotation movements. Valid
     * range: [0.0, 1.0].
     * @param[in] ref_positions_tracking Increase this weight to make the robot track closer to the
     * reference joint positions specified using SetNullSpacePosture(). Valid range: [0.1, 1.0].
     * @throw std::invalid_argument if any of the input parameters is outside its valid range.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note The default value is provided for each parameter.
     * @note Applicable control modes: RT_CARTESIAN_MOTION_FORCE, NRT_CARTESIAN_MOTION_FORCE,
     * NRT_SUPER_PRIMITIVE.
     * @note This function blocks until the request is successfully delivered.
     * @warning The optimization weights are reset to the provided default values every time the
     * robot enters an applicable control mode.
     */
    void SetNullSpaceObjectives(double linear_manipulability = 0.0,
        double angular_manipulability = 0.0, double ref_positions_tracking = 0.5);

    /**
     * @brief [Blocking] Set Cartesian axes to enable force control while in the Cartesian
     * motion-force control modes. Axes not enabled for force control will be motion-controlled.
     * @param[in] enabled_axes Flags to enable/disable force control for certain Cartesian axes in
     * the force control reference frame (configured by SetForceControlFrame()). The axis order is
     * \f$ [X, Y, Z, Rx, Ry, Rz] \f$.
     * @param[in] max_linear_vel For linear Cartesian axes that are enabled for force control, limit
     * the moving velocity to these values as a protection mechanism in case of contact loss. The
     * axis order is \f$ [X, Y, Z] \f$. Valid range: [0.005, 2.0]. Unit: \f$ [m/s] \f$.
     * @throw std::invalid_argument if [max_linear_vel] contains any value outside the valid range.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note Applicable control modes: RT_CARTESIAN_MOTION_FORCE, NRT_CARTESIAN_MOTION_FORCE,
     * NRT_SUPER_PRIMITIVE.
     * @note This function blocks until the request is successfully delivered.
     * @note If not set, force control is disabled for all Cartesian axes by default.
     * @warning The maximum linear velocity protection for force control axes is only effective
     * under active force control (i.e. passive force control disabled), see
     * SetPassiveForceControl().
     * @warning Force control is disabled for all Cartesian axes and [max_linear_vel] is reset to
     * its default value [1.0, 1.0, 1.0] every time the robot enters an applicable control mode.
     * @warning Moment control, i.e. force control of any of the rotational axes Rx, Ry and Rz,
     * comes with conditions that the robot only checks once it applies the setting. If any of them
     * is not met, the robot faults: no maximum contact moment is set (see SetMaxContactWrench()),
     * and the robot has a 6-axis F/T sensor at the flange.
     */
    void SetForceControlAxis(const std::array<bool, kCartDoF>& enabled_axes,
        const std::array<double, kCartDoF / 2>& max_linear_vel = {1.0, 1.0, 1.0});

    /**
     * @brief [Blocking] Set reference frame for force control while in the Cartesian motion-force
     * control modes. Same as the force control frame [forceCoord] of the Cartesian motion-force
     * primitives in Flexiv Elements, e.g. MoveTraj, the force control frame is given by its
     * orientation relative to a reference coordinate, which also sets how the frame moves.
     * @param[in] root_coord Reference coordinate of [T_in_root], which sets how the force control
     * frame moves:
     * - CoordType::WORLD: the world frame. The force control frame stays fixed in the world frame.
     * - CoordType::TCP_START: the TCP frame at the moment this function is called, as last
     *   received in states(). The force control frame then stays fixed in the world frame. The
     *   orientation of the TCP is taken from the latest robot states the client received, so call
     *   it with fresh states and while the TCP is not rotating, otherwise the frame lags behind
     *   the actual TCP.
     * - CoordType::TCP_ONLINE: the TCP frame. The force control frame stays fixed in the TCP frame,
     *   i.e. rotates with the TCP. CoordType::TCP is a deprecated alias of it.
     * @param[in] T_in_root Transformation from [root_coord] to the user-defined force control
     * frame: \f$ ^{root}T_{force} \in \mathbb{R}^{7 \times 1} \f$. Consists of \f$ \mathbb{R}^{3
     * \times 1} \f$ position and \f$ \mathbb{R}^{4 \times 1} \f$ quaternion: \f$ [x, y, z, q_w,
     * q_x, q_y, q_z]^T \f$. Unit: \f$ [m]:[] \f$. Only the orientation is used: the position part
     * is ignored and force control always acts at the TCP. An identity transformation is provided
     * as default.
     * @throw std::invalid_argument if [root_coord] is invalid, or if [T_in_root] contains NaN,
     * infinite, or out-of-float-range value, or a (close to) zero quaternion. The quaternion is
     * normalized before being sent.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if the robot rejected the request because force control is enabled
     * for any Cartesian axis, if [root_coord] is CoordType::TCP_START and no TCP pose has been
     * received yet, or if failed to deliver the request to the connected robot.
     * @note Applicable control modes: RT_CARTESIAN_MOTION_FORCE, NRT_CARTESIAN_MOTION_FORCE,
     * NRT_SUPER_PRIMITIVE.
     * @note This function blocks until the request is successfully delivered.
     * @note This function can only be called while force control is disabled for all Cartesian
     * axes, e.g. after entering the control mode and before calling SetForceControlAxis(), so that
     * the force-controlled axes never turn while in use.
     * @note If not set, the force control frame is the TCP frame, i.e. CoordType::TCP_ONLINE with
     * an identity transformation.
     * @warning The force control frame is reset to the TCP frame every time the robot enters an
     * applicable control mode.
     * @par Force control frame
     * In Cartesian motion-force control modes, the target pose and twist are expressed in the
     * world frame, whereas the target wrench, stiffness, damping ratio, maximum contact wrench,
     * force-controlled axes and their maximum linear velocity apply along the axes of the force
     * control frame. Motion and force control are selected in the same frame, so the
     * force-controlled and motion-controlled axes are always complementary along the axes of the
     * force control frame, and the component of the motion command along the force-controlled axes
     * is always removed. It's therefore recommended but not required to set the target pose such
     * that the actual robot motion direction(s) are orthogonal to the force direction(s).
     */
    void SetForceControlFrame(CoordType root_coord,
        const std::array<double, kPoseSize>& T_in_root = {0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0});

    /**
     * @brief [Blocking] Enable or disable passive force control for the Cartesian motion-force
     * control modes. When enabled, an open-loop force controller will be used to feed forward the
     * target wrench, i.e. passive force control. When disabled, a closed-loop force controller will
     * be used to track the target wrench, i.e. active force control.
     * @param[in] is_enabled True: enable; false: disable. By default, passive force control is
     * disabled and active force control is used.
     * @throw std::logic_error if the robot is not in the correct control mode.
     * @throw std::runtime_error if the robot rejected the request because force control is enabled
     * for any Cartesian axis, or if failed to deliver the request to the connected robot.
     * @note Applicable control modes: RT_CARTESIAN_MOTION_FORCE, NRT_CARTESIAN_MOTION_FORCE.
     * NRT_SUPER_PRIMITIVE always uses active force control.
     * @note This function blocks until the request is successfully delivered.
     * @note This function can only be called while force control is disabled for all Cartesian
     * axes, e.g. after entering the control mode and before calling SetForceControlAxis(), so that
     * the gains of the force control loop never change while it is in use.
     * @warning Passive force control is disabled again every time the robot enters an applicable
     * control mode.
     * @par Difference between active and passive force control
     * Active force control uses a feedback loop to reduce the error between target wrench and
     * measured wrench. This method results in better force tracking performance, but at the cost of
     * additional Cartesian damping which could potentially decrease motion tracking performance. On
     * the other hand, passive force control simply feeds forward the target wrench. This methods
     * results in worse force tracking performance, but is more robust and does not introduce
     * additional Cartesian damping. The choice of active or passive force control depends on the
     * actual application.
     */
    void SetPassiveForceControl(bool is_enabled);

    //======================================== IO CONTROL ========================================
    /**
     * @brief [Blocking] Set one or more digital output ports, including 16 on the control box plus
     * 2 inside the wrist connector.
     * @param[in] digital_outputs A map of {port_index, port_value}. For [port_index], the valid
     * range is [0, 17]. For [port_value], true: set port high, false: set port low. For example,
     * {{1, true}, {3, false}, {10, true}}.
     * @throw std::invalid_argument if any provided port index is outside the valid range.
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note This function blocks until the request is successfully delivered.
     */
    void SetDigitalOutputs(const std::map<unsigned int, bool>& digital_outputs);

    /**
     * @brief [Non-blocking] Current reading from all digital input ports, including 16 on the
     * control box plus 2 inside the wrist connector.
     * @return A boolean array whose index corresponds to that of the digital input ports.
     * True: port high; false: port low.
     */
    std::array<bool, kIOPorts> digital_inputs() const;

private:
    class RDK_HIDDEN Impl;
    std::unique_ptr<Impl> pimpl_;

    friend class Device;
    friend class FileIO;
    friend class GlobalVars;
    friend class Gripper;
    friend class Maintenance;
    friend class Model;
    friend class Safety;
    friend class Tool;
    friend class WorkCoord;
};

} /* namespace rdk */
} /* namespace flexiv */

#endif /* FLEXIV_RDK_ROBOT_HPP_ */
