
cmake_minimum_required(VERSION 3.20)

project(vlm_guided_motion_planning LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(CTest)

set(CMAKE_CXX_EXTENSIONS OFF)

# Create an INTERFACE library named vmp_core.
add_library(vlm_planning_core STATIC
    src/bicycle_model.cpp
    src/control_sampling.cpp
    src/candidate_trajectories.cpp
    src/collision_check.cpp
    src/trajectory_scoring.cpp
    src/planner.cpp
    src/pure_pursuit.cpp
    src/trajectory_tracking.cpp
    src/carla_adapter.cpp
    )

target_compile_features(vlm_planning_core INTERFACE cxx_std_20)

target_include_directories(vlm_planning_core PUBLIC 
    "${PROJECT_SOURCE_DIR}/include"
)

function(enable_project_warnings target)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endfunction()

set_target_properties(vlm_planning_core PROPERTIES 
    POSITION_INDEPENDENT_CODE ON
)

add_library(vlm_carla_bridge SHARED
    src/carla_bridge.cpp
)

target_link_libraries(vlm_carla_bridge PRIVATE
    vlm_planning_core
)

enable_project_warnings(vlm_carla_bridge)

if(BUILD_TESTING)
    # Create vmp_smoke_test from tests/smoke_test.cpp.
    # add_executable(vlm_planning_smoke_test tests/smoke_test.cpp)
    add_executable(vlm_planning_tests tests/vlm_planning_tests.cpp)

    target_link_libraries(vlm_planning_tests PRIVATE 
        vlm_planning_core
        vlm_carla_bridge
    )
    enable_project_warnings(vlm_planning_core)

    set(VLM_PLANNING_TEST_NAMES
        SmokeCpp20
        BicycleStraight
        BicycleTurning
        BicycleAcceleration
        BicycleInvalidWheelbase
        BicycleInvalidTime

        TrajectoryZeroSteps
        TrajectoryStraight
        TrajectoryBraking
        TrajectoryTurning
        TrajectoryInvalidTime
        
        MidpointAccelerationFromRest
        MidpointBrakingAtHeading
        MidpointTurningAccuracy
        MidpointInvalidWheelbase
        MidpointInvalidTime
        
        TrajectoryEulerDefault
        TrajectoryMidpointAcceleration
        TrajectoryMidpointBraking
        TrajectoryMidpointCircularArc
        TrajectoryMidpointInvalidTime

        BicycleSteeringBoundary
        BicycleSteeringOutOfRange
        BicycleAccelerationBoundaries
        BicycleAccelerationOutOfRange
        BicycleInvalidLimitConfiguration
        TrajectoryRejectsUnsafeControl
        
        BicycleInvalidMaxSpeed
        BicycleStateSpeedOutOfRange
        BicycleMaxSpeedBoundary
        BicycleRejectsOverspeed
        BicycleStopsWithinStep
        BicycleStoppedRemainsStationary
        TrajectoryStopsAndStaysStopped

        ControlSequenceEmpty
        ControlSequenceAccelerateThenBrake
        ControlSequenceSteerThenStraight
        ControlSequenceMatchesConstant
        ControlSequenceRejectsInvalidControl
        ControlSequenceStopsThenAccelerates
        
        SteeringRateBoundary
        SteeringRateRejectsJump
        SteeringRateSequenceAllowed
        SteeringRateSequenceRejected
        SteeringRateInvalidConfiguration
        SteeringRateInitialState
        SteeringStateInvalid
        
        ControlGridSixOptions
        ControlGridSingleOption
        ControlGridEmptyInputs
        ControlGridPreservesDuplicates
        ControlGridRejectsNonFinite
        
        CandidateRolloutTwoControls
        CandidateRolloutPreservesOrder
        CandidateRolloutEmpty
        CandidateRolloutMatchesSimulator
        CandidateRolloutRejectsInvalidControl
        CandidateRolloutRejectsFutureOverspeed

        CandidateFilterMixed
        CandidateFilterPreservesOrder
        CandidateFilterEmpty
        CandidateFilterAllRejected
        CandidateFilterFutureOverspeed
        CandidateFilterSteeringRate
        CandidateFilterMatchesSimulator
        CandidateFilterBadRequest
        
        CollisionDirectHit
        CollisionClear
        CollisionBetweenStates
        CollisionTangent
        CollisionEndpointClamp
        CollisionStationary
        CollisionMultipleObstacles
        CollisionEmptyObstacles
        CollisionInvalidInputs
        
        CandidateCollisionMixed
        CandidateCollisionBetweenStates
        CandidateCollisionTangent
        CandidateCollisionAllRejected
        CandidateCollisionPreservesDynamicsReason
        CandidateCollisionEmptyObstacles
        CandidateCollisionInvalidGeometry
        CandidateCollisionEmptyCandidates
        
        ScoreSelectsClosestGoal
        ScoreTargetSpeedTradeoff
        ScoreSteeringEffort
        ScoreTieBreakFirst
        ScoreNoFeasible
        ScoreInvalidConfiguration
        ScoreInvalidFeasibleState
        ScoreAfterCollisionFiltering
        
        PlannerSelectsFeasible
        PlannerNoCandidates
        PlannerAllCollide
        PlannerAllDynamicsRejected
        PlannerPreservesOriginalIndex
        PlannerTieBreakFirst
        PlannerInvalidScoreEmpty
        PlannerInvalidGeometryEmpty
        
        FallbackBrakesToStop
        FallbackBlockedByObstacle
        FallbackHoldsSteering
        PlannerFallbackNotNeeded
        PlannerFallbackNoCandidates
        PlannerFallbackAfterCollision
        PlannerFallbackAlsoRejected
        FallbackInvalidBrakingParameter
        
        PursuitStraight
        PursuitLeft
        PursuitRight
        PursuitRotatedHeading
        PursuitSteeringSaturation
        PursuitSteeringRate
        PursuitCoincidentTarget
        PursuitInvalidInputs
        
        LookaheadFirstBeyond
        LookaheadSkipsBehind
        LookaheadLastForward
        LookaheadNoForward
        LookaheadRotatedHeading
        LookaheadInvalidInputs
        SpeedAcceleratesAndBrakes
        SpeedSaturates
        SpeedNoOvershoot
        SpeedInvalidInputs
        TrackingControllerCompatible

        ClosedLoopStraightCruise
        ClosedLoopAccelerates
        ClosedLoopBrakes
        ClosedLoopTurnsLeft
        ClosedLoopTurnsRight
        ClosedLoopEulerVsMidpoint
        ClosedLoopEmptyReference
        ClosedLoopBehindReference
        ClosedLoopLosesReference
        ClosedLoopSteeringRate
        ClosedLoopInvalidRequest
        ClosedLoopTracksPlannerPath
        
        CarlaFrameStraight
        CarlaFrameYaw90
        CarlaFrameYawMinus90
        CarlaForwardSpeedProjection
        CarlaFrameInvalid
        AckermannStraight
        AckermannSteeringSign
        AckermannAccelerationAndStop
        AckermannSteeringRate
        AckermannInvalidCommand

        BridgeStraight
        BridgeLeft
        BridgeRight
        BridgeRotatedHeading
        BridgeSteeringRate
        BridgeBrake
        BridgeNoForwardWaypoint
        BridgeInvalidInput
        PathMetricsStraightSigns
        PathMetricsCorner
        PathMetricsBeyondEnd
        PathMetricsRejectInvalid

        StopProfileCruise
        StopProfileSlows
        StopProfileBufferAndInvalid

        BridgeStopProfile
        BridgeCrossTrackMetric
        BridgeShadowDisabled
        BridgeShadowSelected
        BridgeShadowInvalidFlag
        RouteCorridorStraight
        RouteCorridorDeparture
        RouteCorridorPastEndpoint
        RouteCorridorCorner
        RouteCorridorInvalid
        PlannerCorridorReranks
        PlannerCorridorAllRejected
        PlannerCorridorInvalidSetup
        BridgeShadowCorridorRejectsOffRoute
        
        # P2.3D.2C - Stopping Response Compensation
        StopResponseDelayZero
        StopResponseDelayAddsDistance
        StopResponseDelayInvalid
        BridgeStopResponseEarlierBraking
        BridgeStopResponseInvalid
         # P2.3D.3A - Planner-Assisted Steering
        BridgePlannerModeShadowUnchanged
        BridgePlannerModeSteeringApplied
        BridgePlannerModeNearStopFallback
        BridgePlannerModeOffRouteFallback
        BridgePlannerModeInvalid
        BridgePlannerModeDeterministic
        BridgeRateBaselineBound
        BridgeRatePlannerBound
        BridgeRateDisabledComparison
        BridgeRateNearStopFallback
        # P2.3D.3C - Smoothness-aware scoring
        ScoreSteeringChangeReorders
        ScoreSteeringChangeUsesReference
        ScoreSteeringChangeInvalid
        
        # P2.3D.4A - Longitudinal target guard
        LongitudinalGuardAcceptsAcceleration
        LongitudinalGuardRejectsAccelerationAtStop
        LongitudinalGuardRejectsOvershoot
        LongitudinalGuardInvalidInputs
        LongitudinalGuardAllowsBraking
        
        # P2.3D.4A.2 - Longitudinal diagnostics
        BridgeLongitudinalDiagnosticDisabled
        BridgeLongitudinalDiagnosticAcceptsCruise
        BridgeLongitudinalDiagnosticRejectsStopAcceleration
        BridgeLongitudinalDiagnosticAcceptsBraking
        BridgeLongitudinalDiagnosticNoFeasible

        # P2.3D.4A.6 - Longitudinal state machine
        LongitudinalFsmCruiseToApproach
        LongitudinalFsmMonotonicTarget
        LongitudinalFsmCapturesAndLatchesHold
        LongitudinalFsmNoFalseCapture
        LongitudinalFsmEmergencyPriority
        LongitudinalFsmInvalidInputs

        # P2.3D.4A.6B - C ABI longitudinal FSM shadow
        BridgeFsmShadowCruise
        BridgeFsmShadowApproachCap
        BridgeFsmShadowHold
        BridgeFsmShadowEmergency
        BridgeFsmShadowInvalid

        # P2.3D.5B.1 - Obstacle-aware decisions
        ObstacleDecisionContinue
        ObstacleDecisionAvoid
        ObstacleDecisionStop
        ObstacleDecisionInvalid
        ObstacleDecisionPlannerIntegration

        # P2.3D.5B.2 - CARLA obstacle decision shadow
        BridgeObstacleDecisionNotEvaluated
        BridgeObstacleDecisionContinue
        BridgeObstacleDecisionStop
        
        # P2.3D.5C.1 - Early obstacle stopping risk
        StopRiskNoObstacleAhead
        StopRiskContinue
        StopRiskBrakeRequired
        StopRiskInsufficientDistance
        StopRiskLateralAndRotated
        StopRiskInvalidInputs

        # P2.3D.5C.2 - CARLA stopping-risk shadow
        BridgeStopRiskNoObstacleAhead
        BridgeStopRiskContinue
        BridgeStopRiskEarlyVsPlanner
        BridgeStopRiskInsufficientDistance
        BridgeStopRiskRotatedFrame
        BridgeStopRiskInvalidInputs

    )
    
    
    # Register it with CTest using add_test().
    foreach(test_name IN LISTS VLM_PLANNING_TEST_NAMES)
        add_test(NAME "${test_name}" COMMAND vlm_planning_tests "${test_name}")    
    endforeach()
    
    
endif()
