# OMOKAI_F2_CANONICAL_R1_TRAIL_HYBRID_V1
#!/usr/bin/env python3
# OMOKAI_FLEET_V6_PASSIVE_HOLD_COHORT_ONLY_V6_1
# OMOKAI_FLEET_F2_FINALIZATION_HANDOFF_V6_2
# OMOKAI_FLEET_F2_FINALIZATION_RESUME_BARRIER_V6_3
# OMOKAI_FLEET_F2_RECOVERY_AWARE_RESUME_V6_4
# OMOKAI_FLEET_F2_COUPLED_COLUMN_V6_5
# OMOKAI_FLEET_F2_SEQUENTIAL_ADAPTIVE_SPACING_V6_6
# OMOKAI_FLEET_F2_TIGHT_SEQUENTIAL_ALIGNMENT_V6_7
# OMOKAI_FLEET_F2_TIGHT_SEQUENTIAL_ALIGNMENT_V6_7_1
# OMOKAI_FLEET_F2_TIGHT_CATCHUP_V6_8
# OMOKAI_FLEET_F2_THREE_ROBOT_VELOCITY_GOVERNOR_V6_9
# OMOKAI_FLEET_F2_TRAIL_CONVOY_PATH_SPIN_V6_11
# OMOKAI_FLEET_F2_TRUE_SHARED_MASTER_PATH_V6_12
# OMOKAI_FLEET_F2_PREDICTIVE_SMOOTH_MERGE_HOLD_V6_12_2
# OMOKAI_FLEET_F2_ISOLATED_CONTINUOUS_FORMATION_V7_1
# OMOKAI_FLEET_PRESERVED_FRONT_OPERATOR_RESUME_V6
# OMOKAI_FLEET_NORMAL_NAV2_SEQUENTIAL_RESUME_V5
# OMOKAI_FLEET_PREMOTION_SETTLE_RAMP_V4
# OMOKAI_FLEET_ATOMIC_COHORT_PAUSE_RESUME_V3
# OMOKAI_FLEET_EXACT_MULTIROBOT_ROUTE_PAUSE_RESUME_V1
# OMOKAI_OLD_PAUSE_RESUME_UNIFIED_FLEET_TRACTION_TUNED_V1
# OMOKAI_FLEET_F2_COLUMN_FORMATION_MOVEMENT_V1
# OMOKAI_FLEET_F2_V1_3_ABORT_RETRY_AND_LOAD_SHAPING
# OMOKAI_FLEET_F2_V1_8_PHYSICAL_RECOVERY_CONTINUITY
# OMOKAI_FLEET_F2_V1_4_SEQUENTIAL_PRESLOT_FOLLOWER_RECOVERY
# OMOKAI_FLEET_F2_V1_5_ADAPTIVE_ENTRY_TIMEOUT_RACE_FIX
# OMOKAI_FLEET_F2_V1_6_LEADER_POSE_COMPLETION_RUNTIME_LOAD_SHAPING
# OMOKAI_FLEET_F2_V1_7_ACTION_SAFE_CANCEL_LEADER_ANCHORED_FINALIZATION_CPU
"""Fleet column movement with an exact shared master path.

V6.12 computes one planner path for the selected leader before convoy motion.
V6.12.2 keeps that exact frozen path but replaces mandatory P0 staging with a
predictive rolling merge. Each follower intercepts a fixed future station behind
its predecessor while upstream robots are smoothly paced as a group. A preserved
FollowPath pause is used only as a last-resort true hold when rolling catch-up is
not feasible. Arc-length spacing governs speed. No direct cmd_vel publisher is
introduced.
"""

from __future__ import annotations

import copy
import json
import math
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Set, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, Quaternion, Vector3Stamped
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Path as NavPath
from omokai_fleet_interfaces.msg import FleetState
from omokai_fleet_interfaces.srv import SetFleetMode, StartColumn
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


ROBOT_ROUTE_PREFIX = '__omokai_selected_robot__:'
# OMOKAI_FLEET_ROUTE_MANAGER_GENERATION_GUARD_V1
# Every asynchronous front-action callback carries an immutable dispatch
# generation and the event objects belonging to that dispatch. This mirrors
# multi_robot_route_manager: a delayed callback from a pre-pause action can
# never mutate the fresh post-resume action.
@dataclass
class RobotView:
    robot_id: str
    pose: Pose = field(default_factory=Pose)
    pose_ready: bool = False
    localization_ready: bool = False
    navigation_state: str = 'UNKNOWN'
    route_active: bool = False


@dataclass
class GoalTicket:
    robot_id: str
    generation: int
    target: PoseStamped
    label: str
    accepted_event: threading.Event = field(default_factory=threading.Event)
    result_event: threading.Event = field(default_factory=threading.Event)
    accepted: bool = False
    status: int = GoalStatus.STATUS_UNKNOWN
    error: str = ''
    local_timeout_reason: str = ''
    goal_handle: Optional[Any] = None
    cancel_future: Optional[Any] = None
    internal_cancel_requested: bool = False
    internal_cancel_reason: str = ''
    fleet_pause_requested: bool = False
    fleet_pause_terminal: bool = False
    fleet_pause_started_wall: Optional[float] = None
    fleet_resume_count: int = 0
    execution_mode: str = 'NAVIGATE_TO_POSE'
    follow_path: Optional[NavPath] = None
    follow_final_s: Optional[float] = None
    follow_command_end_s: Optional[float] = None


class ColumnFormationCoordinator(Node):
    """Move the Fleet as one leader-trail convoy with bounded path-aware spins."""

    def __init__(self) -> None:
        super().__init__('omokai_column_formation_coordinator')
        self.callback_group = ReentrantCallbackGroup()
        self.lock = threading.RLock()

        self.declare_parameter('robot_ids', ['robot_1', 'robot_2', 'robot_3'])
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter(
            'router_action_name', '/omokai/navigation/navigate_to_pose'
        )
        self.declare_parameter('fleet_state_topic', '/omokai/fleet/state')
        self.declare_parameter('set_mode_service', '/omokai/fleet/set_mode')
        self.declare_parameter('fleet_cancel_service', '/omokai/fleet/cancel')
        self.declare_parameter(
            'pause_request_topic', '/omokai/navigation/pause_request'
        )
        self.declare_parameter(
            'resume_request_topic', '/omokai/navigation/resume_request'
        )
        self.declare_parameter(
            'cancel_request_topic', '/omokai/navigation/cancel_request'
        )
        self.declare_parameter('default_spacing_m', 0.50)
        self.declare_parameter('minimum_spacing_m', 0.40)
        self.declare_parameter('maximum_spacing_m', 1.80)
        self.declare_parameter('control_hz', 2.0)
        self.declare_parameter('status_publish_hz', 2.0)
        self.declare_parameter('router_wait_timeout_sec', 5.0)
        self.declare_parameter('mode_service_timeout_sec', 5.0)
        self.declare_parameter('leader_goal_timeout_sec', 600.0)
        self.declare_parameter('leader_pose_accept_position_m', 0.30)
        self.declare_parameter('leader_pose_accept_yaw_rad', 0.30)
        self.declare_parameter('leader_pose_accept_stable_sec', 1.5)
        self.declare_parameter('leader_no_progress_timeout_sec', 35.0)
        self.declare_parameter('leader_progress_improvement_m', 0.05)
        self.declare_parameter('leader_cancel_result_grace_sec', 3.0)
        self.declare_parameter('internal_cancel_ack_timeout_sec', 2.0)
        self.declare_parameter('final_slot_timeout_sec', 120.0)
        self.declare_parameter('goal_accept_timeout_sec', 8.0)
        self.declare_parameter('leader_abort_retry_count', 2)
        self.declare_parameter('leader_abort_retry_backoff_sec', 3.0)
        self.declare_parameter('leader_retry_ready_timeout_sec', 12.0)
        self.declare_parameter('leader_retry_hold_followers', True)
        self.declare_parameter('follower_finalization_retry_count', 2)
        self.declare_parameter('follower_retry_backoff_sec', 3.0)
        self.declare_parameter('follower_retry_ready_timeout_sec', 12.0)
        self.declare_parameter('pre_slot_distance_m', 0.35)
        self.declare_parameter('pre_slot_min_distance_m', 0.20)
        self.declare_parameter('pre_slot_clearance_m', 0.46)
        self.declare_parameter('pre_slot_distance_step_m', 0.05)
        self.declare_parameter('pre_slot_max_approach_angle_rad', 1.05)
        # V6.7: Never dispatch a sharp pre-slot approach directly. If the
        # current heading would require more than the preferred turn, first
        # align heading in place using the existing Nav2 / gentle Spin path.
        self.declare_parameter('pre_slot_heading_alignment_enabled', True)
        self.declare_parameter('pre_slot_heading_alignment_timeout_sec', 45.0)
        self.declare_parameter('pre_slot_heading_alignment_yaw_tolerance_rad', 0.18)
        # Once staged finalization begins, downstream followers remain held until
        # their immediate predecessor is confirmed in its final slot.
        self.declare_parameter('strict_finalization_after_handoff_v6_7', True)
        self.declare_parameter('pre_slot_timeout_sec', 120.0)
        self.declare_parameter('follower_no_progress_timeout_sec', 25.0)
        self.declare_parameter('follower_progress_improvement_m', 0.04)
        self.declare_parameter('follower_cancel_result_grace_sec', 3.0)
        self.declare_parameter('finalization_settle_sec', 2.5)
        # F2_FINALIZATION_HANDOFF_V6_2
        # Preserve safe downstream predecessor-following across the leader-to-
        # finalization transition. Strict sequential holding remains the fallback
        # whenever spacing, geometry, localization, or physical state is unsafe.
        self.declare_parameter('finalization_handoff_enabled', True)
        self.declare_parameter('finalization_handoff_timeout_sec', 28.0)
        self.declare_parameter('finalization_handoff_stable_sec', 1.0)
        self.declare_parameter('finalization_handoff_min_clearance_fraction', 0.65)
        self.declare_parameter('finalization_handoff_min_longitudinal_m', 0.25)
        self.declare_parameter('finalization_handoff_max_lateral_m', 0.70)
        self.declare_parameter('follower_pose_accept_position_m', 0.18)
        self.declare_parameter('follower_pose_accept_yaw_rad', 0.30)
        self.declare_parameter('follower_update_min_interval_sec', 4.0)
        self.declare_parameter('follower_update_distance_m', 0.38)
        self.declare_parameter('follower_update_yaw_rad', 0.25)
        self.declare_parameter('follower_updates_per_cycle', 1)
        # V6.5 coupled-column movement. These dedicated parameters intentionally
        # bypass the historical 6s/0.60m follower load-shaping overrides used by
        # legacy progressive departure. The router/Nav2/safety stack remains the
        # only motion path; Fleet never publishes cmd_vel.
        # V6.6: Restore the proven sequential departure architecture. The V6.5
        # coupled trajectory code remains available in-source for diagnosis/rollback,
        # but is disabled by default because rapid follower goal replacement caused
        # repeated Nav2 cancel/replan handoffs in the real three-robot run.
        self.declare_parameter('coupled_column_enabled', False)
        self.declare_parameter('coupled_acquisition_distance_m', 2.20)
        self.declare_parameter('coupled_initial_preview_m', 0.45)
        self.declare_parameter('coupled_trajectory_sample_distance_m', 0.05)
        self.declare_parameter('coupled_update_min_interval_sec', 1.50)
        self.declare_parameter('coupled_update_distance_m', 0.18)
        self.declare_parameter('coupled_update_yaw_rad', 0.18)
        self.declare_parameter('coupled_updates_per_cycle', 2)
        self.declare_parameter('coupled_spacing_governor_enabled', True)
        self.declare_parameter('coupled_spacing_governor_start_fraction', 0.90)
        self.declare_parameter('coupled_spacing_deadband_m', 0.12)
        self.declare_parameter('coupled_spacing_hard_error_m', 0.42)
        self.declare_parameter('coupled_min_speed_percent', 35.0)
        # V6.8 tight sequential catch-up. Ordered release is retained, but release happens
        # early and the already-existing Nav2 SpeedLimit governor temporarily slows
        # only the predecessor whose follower is falling behind. No cmd_vel is added.
        # Follower goals refresh at a moderate rate: much slower than V6.5 coupled
        # replacement, but fast enough to avoid V6.7's visibly stale 12 s targets.
        self.declare_parameter('sequential_release_fraction_v6_6', 0.56)
        self.declare_parameter('sequential_min_release_distance_m_v6_6', 0.28)
        self.declare_parameter('sequential_spacing_governor_enabled', True)
        self.declare_parameter('sequential_spacing_deadband_m', 0.07)
        self.declare_parameter('sequential_spacing_hard_error_m', 0.22)
        self.declare_parameter('sequential_min_speed_percent', 60.0)
        self.declare_parameter('sequential_speed_slew_percent_per_sec', 10.0)

        # V6.9: coordinated three-robot velocity governor. Speed coordination is
        # always active for every released robot. Geometry only changes how
        # strongly exact spacing is enforced; it never disables coordination.
        self.declare_parameter('formation_velocity_governor_v6_9_enabled', True)
        self.declare_parameter('formation_strict_deadband_m_v6_9', 0.06)
        self.declare_parameter('formation_relaxed_deadband_m_v6_9', 0.15)
        self.declare_parameter('formation_relaxed_hard_error_m_v6_9', 0.40)
        self.declare_parameter('formation_lateral_relax_start_m_v6_9', 0.18)
        self.declare_parameter('formation_lateral_relax_full_m_v6_9', 0.45)
        self.declare_parameter('formation_heading_relax_start_rad_v6_9', 0.35)
        self.declare_parameter('formation_heading_relax_full_rad_v6_9', 0.90)
        self.declare_parameter('formation_relaxed_gain_v6_9', 0.45)
        self.declare_parameter('formation_max_relative_speed_delta_percent_v6_9', 40.0)
        self.declare_parameter('formation_geometry_log_interval_sec_v6_9', 1.0)

        # V6.10: compact formation + pre-spin + exact final-slot verification.
        # In relaxed geometry, predecessor-heading projection can become negative
        # while the robots are physically metres apart. Blend toward Euclidean
        # separation so catch-up never inverts merely because a follower is
        # laterally offset or turning. Very large gaps may temporarily pace the
        # upstream chain below the normal 60% floor, but the lagging robot remains
        # at its normal Nav2 maximum (100%).
        self.declare_parameter('formation_relaxed_target_extra_m_v6_10', 0.20)
        self.declare_parameter('formation_severe_gap_error_m_v6_10', 0.60)
        self.declare_parameter('formation_severe_catchup_floor_percent_v6_10', 50.0)
        self.declare_parameter('formation_severe_gain_v6_10', 1.0)

        # Pre-spin is a same-position NavigateToPose heading alignment through the
        # existing router/Nav2/safety stack. No direct cmd_vel publisher is added.
        self.declare_parameter('pre_spin_enabled_v6_10', True)
        self.declare_parameter('pre_spin_sharp_turn_rad_v6_10', 0.90)
        self.declare_parameter('pre_spin_behind_turn_rad_v6_10', 1.55)
        self.declare_parameter('pre_spin_close_distance_m_v6_10', 0.70)
        self.declare_parameter('pre_spin_close_turn_rad_v6_10', 0.45)
        self.declare_parameter('pre_spin_min_translation_m_v6_10', 0.06)
        self.declare_parameter('pre_spin_upstream_pace_percent_v6_10', 60.0)
        # Do not continuously cancel/replan a follower that is still materially
        # travelling toward its current valid target. Let it finish the segment,
        # then refresh the predecessor-following target.
        self.declare_parameter('follower_active_target_hold_distance_m_v6_10', 0.45)

        # A successful Nav2 result is not sufficient for a Fleet final slot.
        # Verify the stricter F2 pose tolerance and issue a bounded exact correction
        # when needed. Also allow a short router-status propagation grace before
        # terminal drain cancels a just-succeeded final action.
        self.declare_parameter('final_slot_exact_corrections_v6_10', 2)
        self.declare_parameter('terminal_router_success_grace_sec_v6_10', 1.0)

        # V6.11: ant/penguin-style leader-trail convoy. Followers do not chase
        # moving predecessor offsets anymore. Robot 1's actually travelled map
        # trail is the single route lineage; Robot 2 and Robot 3 consume stable
        # breadcrumbs on that trail while path-progress speed coordination keeps
        # approximately equal spacing.
        self.declare_parameter('trail_convoy_enabled_v6_11', True)
        self.declare_parameter('trail_sample_distance_m_v6_11', 0.04)
        self.declare_parameter('trail_release_distance_m_v6_11', 0.28)
        self.declare_parameter('trail_target_lookahead_m_v6_11', 0.50)
        self.declare_parameter('trail_max_segment_m_v6_11', 1.00)
        self.declare_parameter('trail_min_target_advance_m_v6_11', 0.16)
        self.declare_parameter('trail_strict_deadband_m_v6_11', 0.06)
        self.declare_parameter('trail_relaxed_deadband_m_v6_11', 0.16)
        self.declare_parameter('trail_lateral_relax_m_v6_11', 0.35)
        self.declare_parameter('trail_severe_gap_error_m_v6_11', 0.50)
        self.declare_parameter('trail_severe_speed_floor_percent_v6_11', 45.0)
        self.declare_parameter('trail_relative_speed_gain_percent_per_m_v6_11', 90.0)
        self.declare_parameter('trail_max_relative_speed_delta_percent_v6_11', 45.0)
        self.declare_parameter('trail_velocity_log_interval_sec_v6_11', 1.0)

        # Spin is path-event-only in V6.11. A temporary follower target being
        # behind is NOT a reason to spin. Spin is allowed only when the actual
        # route entry points almost directly behind the robot, or when a sharp
        # corner exists on the recorded leader trail and the follower reaches it.
        self.declare_parameter('trail_spin_enabled_v6_11', True)
        self.declare_parameter('trail_entry_behind_turn_rad_v6_11', 2.35)
        self.declare_parameter('trail_sharp_turn_rad_v6_11', 1.55)
        self.declare_parameter('trail_turn_window_m_v6_11', 0.18)
        self.declare_parameter('trail_turn_scan_step_m_v6_11', 0.05)
        self.declare_parameter('trail_turn_arrival_m_v6_11', 0.18)
        self.declare_parameter('trail_spin_group_pace_percent_v6_11', 35.0)
        self.declare_parameter(
            'trail_plan_topics_v6_11',
            [
                '/robot_1/plan',
                '/omokai_tb3_rgbd1/plan',
                '/omokai_tb3_rgbd2/plan',
            ],
        )
        self.declare_parameter('trail_plan_stale_sec_v6_11', 2.0)
        self.declare_parameter('trail_plan_spin_lookahead_m_v6_11', 0.32)

        # Final follower slots live on the same trail at S_goal-spacing and
        # S_goal-2*spacing. 0.22 m matches observed Nav2 stopping capability and
        # avoids aborting an otherwise correct column for a 2-3 cm excess.
        self.declare_parameter('trail_final_position_accept_m_v6_11', 0.22)
        self.declare_parameter('trail_final_yaw_accept_rad_v6_11', 0.30)
        self.declare_parameter('trail_final_timeout_sec_v6_11', 180.0)
        self.declare_parameter('trail_final_corrections_v6_11', 1)

        # V6.12 TRUE SHARED MASTER PATH. One planner-generated path is frozen
        # before cruise. Followers may use short NavigateToPose staging moves only
        # to acquire their initial slots; after acquisition, all three robots use
        # FollowPath suffixes of exactly the same master geometry.
        self.declare_parameter('shared_master_path_v6_12_enabled', True)
        self.declare_parameter(
            'shared_follow_path_router_action_v6_12',
            '/omokai/navigation/follow_path',
        )
        self.declare_parameter('shared_master_plan_timeout_sec_v6_12', 15.0)
        self.declare_parameter('shared_master_planner_id_v6_12', '')
        self.declare_parameter('shared_master_sample_m_v6_12', 0.05)
        self.declare_parameter('shared_backward_extension_extra_m_v6_12', 0.12)
        self.declare_parameter('shared_acquire_release_m_v6_12', 0.55)
        self.declare_parameter('shared_acquire_hold_percent_v6_12', 5.0)
        self.declare_parameter('shared_stage_position_accept_m_v6_12', 0.24)
        self.declare_parameter('shared_stage_yaw_accept_rad_v6_12', 0.45)
        self.declare_parameter('shared_stage_corrections_v6_12', 1)
        self.declare_parameter('shared_spacing_deadband_m_v6_12', 0.06)
        self.declare_parameter('shared_spacing_severe_error_m_v6_12', 0.35)
        self.declare_parameter('shared_spacing_hard_error_m_v6_12', 0.75)
        self.declare_parameter('shared_spacing_gain_percent_per_m_v6_12', 120.0)
        self.declare_parameter('shared_spacing_normal_floor_percent_v6_12', 55.0)
        self.declare_parameter('shared_spacing_severe_floor_percent_v6_12', 20.0)
        self.declare_parameter('shared_spacing_hard_floor_percent_v6_12', 10.0)
        self.declare_parameter('shared_speed_slew_percent_per_sec_v6_12', 30.0)
        self.declare_parameter('shared_final_s_tolerance_m_v6_12', 0.08)
        self.declare_parameter('shared_final_lateral_tolerance_m_v6_12', 0.14)
        self.declare_parameter('shared_final_position_tolerance_m_v6_12', 0.16)
        self.declare_parameter('shared_final_yaw_tolerance_rad_v6_12', 0.30)
        self.declare_parameter('shared_final_endpoint_compensation_m_v6_12', 0.18)
        self.declare_parameter('shared_final_corrections_v6_12', 2)
        self.declare_parameter('shared_path_retry_count_v6_12', 2)
        self.declare_parameter('shared_path_retry_ready_timeout_sec_v6_12', 30.0)
        # Spin is not a generic pre-spin. Entry Spin requires an actual master
        # path tangent almost directly behind the robot. Corner Spin requires a
        # genuine sharp turn on that same frozen master path.
        self.declare_parameter('shared_path_spin_enabled_v6_12', True)
        self.declare_parameter('shared_entry_behind_turn_rad_v6_12', 2.35)
        self.declare_parameter('shared_corner_turn_rad_v6_12', 1.55)
        self.declare_parameter('shared_corner_window_m_v6_12', 0.20)
        self.declare_parameter('shared_corner_arrival_m_v6_12', 0.16)
        self.declare_parameter('shared_corner_group_pace_percent_v6_12', 20.0)

        # V6.12.2 predictive smooth rolling acquisition. Followers no longer
        # have to drive back to P0. A fixed intercept station is predicted from
        # follower ETA and predecessor path speed; upstream speed is smoothly
        # shaped while the merge is active. True preserved-path hold is a rare
        # fallback only after the rolling controller reaches its minimum pace.
        self.declare_parameter('predictive_merge_v6_12_2_enabled', True)
        self.declare_parameter('predictive_release_extra_m_v6_12_2', 0.10)
        self.declare_parameter('predictive_nominal_follower_speed_mps_v6_12_2', 0.20)
        self.declare_parameter('predictive_min_eta_speed_mps_v6_12_2', 0.08)
        self.declare_parameter('predictive_max_path_speed_mps_v6_12_2', 0.40)
        self.declare_parameter('predictive_turn_rate_radps_v6_12_2', 0.65)
        self.declare_parameter('predictive_eta_settle_sec_v6_12_2', 0.35)
        self.declare_parameter('predictive_horizon_sec_v6_12_2', 7.0)
        self.declare_parameter('predictive_path_lateral_accept_m_v6_12_2', 0.30)
        self.declare_parameter('predictive_path_heading_accept_rad_v6_12_2', 0.40)
        self.declare_parameter('predictive_min_gap_m_v6_12_2', 0.25)
        self.declare_parameter('predictive_gap_accept_extra_m_v6_12_2', 0.30)
        self.declare_parameter('predictive_soft_gap_extra_m_v6_12_2', 0.10)
        self.declare_parameter('predictive_hard_gap_extra_m_v6_12_2', 0.45)
        self.declare_parameter('predictive_min_rolling_percent_v6_12_2', 15.0)
        self.declare_parameter('predictive_upstream_slew_percent_per_sec_v6_12_2', 12.0)
        self.declare_parameter('predictive_true_hold_confirm_sec_v6_12_2', 1.50)
        self.declare_parameter('predictive_true_hold_safe_extra_m_v6_12_2', 0.03)
        self.declare_parameter('predictive_pause_confirm_timeout_sec_v6_12_2', 8.0)
        self.declare_parameter('predictive_resume_confirm_timeout_sec_v6_12_2', 12.0)
        self.declare_parameter('predictive_merge_log_interval_sec_v6_12_2', 1.0)

        # V7.1 isolated continuous formation. Unlike V7.0, no custom Nav2
        # controller/goal-checker/progress-checker is installed. Followers are
        # driven by a standalone controller through a launch-level command mux.
        self.declare_parameter('continuous_formation_v7_1_enabled', True)
        self.declare_parameter('continuous_formation_control_hz_v7_1', 20.0)
        self.declare_parameter('continuous_formation_default_shape_v7_1', 'COLUMN')
        self.declare_parameter('continuous_formation_shape_request_topic_v7_1', '/omokai/fleet/formation/shape_request')
        self.declare_parameter('continuous_formation_target_topic_template_v7_1', '/omokai/fleet/formation/{robot_id}/target')
        self.declare_parameter('continuous_formation_owner_topic_template_v7_1', '/omokai/fleet/formation/{robot_id}/owner')
        self.declare_parameter(
            'continuous_formation_selected_leader_topic_v7_1',
            '/omokai/fleet/formation/selected_leader',
        )
        self.declare_parameter('continuous_formation_history_sample_m_v7_1', 0.015)
        self.declare_parameter('continuous_formation_history_max_m_v7_1', 4.0)
        self.declare_parameter('continuous_formation_acquisition_distance_m_v7_1', 1.20)
        self.declare_parameter('continuous_formation_target_slew_mps_v7_1', 0.40)
        self.declare_parameter('continuous_formation_target_yaw_slew_radps_v7_1', 1.20)
        self.declare_parameter('continuous_formation_good_error_m_v7_1', 0.08)
        self.declare_parameter('continuous_formation_soft_error_m_v7_1', 0.22)
        self.declare_parameter('continuous_formation_hard_error_m_v7_1', 0.65)
        self.declare_parameter('continuous_formation_min_leader_percent_v7_1', 22.0)
        self.declare_parameter('continuous_formation_leader_slew_percent_per_sec_v7_1', 12.0)
        self.declare_parameter('continuous_formation_true_hold_error_m_v7_1', 0.95)
        self.declare_parameter('continuous_formation_true_hold_confirm_sec_v7_1', 2.0)
        self.declare_parameter('continuous_formation_true_hold_release_m_v7_1', 0.42)
        self.declare_parameter('continuous_formation_true_hold_startup_grace_sec_v7_1', 6.0)
        self.declare_parameter('continuous_formation_finalization_radius_m_v7_1', 0.55)
        self.declare_parameter('continuous_formation_final_position_tolerance_m_v7_1', 0.16)
        self.declare_parameter('continuous_formation_final_stable_sec_v7_1', 1.0)
        self.declare_parameter('continuous_formation_final_timeout_sec_v7_1', 75.0)
        self.declare_parameter('continuous_formation_pose_missing_timeout_sec_v7_1', 2.0)
        self.declare_parameter('continuous_formation_log_interval_sec_v7_1', 0.75)

        self.declare_parameter('terminal_router_drain_timeout_sec', 8.0)
        self.declare_parameter('terminal_router_drain_poll_sec', 0.10)
        self.declare_parameter(
            'coupled_speed_limit_topics',
            [
                '/robot_1/speed_limit',
                '/omokai_tb3_rgbd1/speed_limit',
                '/omokai_tb3_rgbd2/speed_limit',
            ],
        )
        self.declare_parameter(
            'follower_update_skip_navigation_states',
            [
                'REPLACING', 'CANCELING', 'PAUSED', 'RECOVERING',
                'RESUME_WAIT', 'RESUME_STABILIZING', 'RESUME_WARMUP',
            ],
        )
        self.declare_parameter('motion_heading_distance_m', 0.06)
        self.declare_parameter('departure_release_fraction', 1.05)
        self.declare_parameter('minimum_departure_release_m', 0.45)
        self.declare_parameter('hold_resume_confirmation_sec', 0.75)
        # Fleet-only atomic cohort pause/resume adapter. Fleet publishes the
        # existing router operator pause request for every active member in one
        # coordinator cycle. The router preserves each complete front action and
        # cancels only its Nav2 backend. Resume reuses the same front action via
        # RESUME_WAIT -> RESUMING -> NAVIGATING; no replacement action is made.
        self.declare_parameter('atomic_pause_resume_enabled', True)
        self.declare_parameter('atomic_resume_collective_stable_sec', 1.5)
        self.declare_parameter('atomic_resume_pending_log_period_sec', 2.0)
        self.declare_parameter('atomic_resume_near_goal_position_m', 0.25)
        self.declare_parameter('atomic_resume_near_goal_yaw_rad', 0.75)
        # Fleet-only pre-motion settle and bounded-ramp transaction.  The
        # normal Route Manager and normal RViz paths never publish these tokens.
        self.declare_parameter('fleet_resume_transaction_enabled', True)
        self.declare_parameter(
            'fleet_resume_command_topic_template',
            '/omokai/navigation/{robot_id}/fleet_resume_command',
        )
        self.declare_parameter(
            'fleet_resume_state_topic_template',
            '/omokai/navigation/{robot_id}/fleet_resume_state',
        )
        self.declare_parameter('fleet_resume_prepare_ack_timeout_sec', 5.0)
        self.declare_parameter('fleet_resume_ready_timeout_sec', 25.0)
        self.declare_parameter('fleet_resume_ramp_timeout_sec', 35.0)
        # V6: Fleet delegates pause/resume mechanics to the router's exact
        # working operator preserved-front-action lifecycle. Pause requests are
        # dispatched atomically; resume requests are sent head-to-tail. The next
        # member is released only after the current member remains NAVIGATING and
        # physically STABLE for the confirmation window.
        self.declare_parameter('fleet_operator_pause_timeout_sec', 12.0)
        self.declare_parameter('fleet_normal_resume_stable_sec', 2.5)
        self.declare_parameter('fleet_normal_resume_start_timeout_sec', 15.0)
        self.declare_parameter('fleet_normal_resume_abort_on_warning', True)
        # Fleet-only dependency-aware column pause/resume. The shared V9 router,
        # command gate, MotionLock, Nav2 and normal Route Manager remain unchanged.
        self.declare_parameter('coordinated_pause_resume_enabled', True)
        self.declare_parameter('coordinated_pause_inter_robot_settle_sec', 0.75)
        self.declare_parameter('coordinated_resume_predecessor_stable_sec', 2.0)
        self.declare_parameter('coordinated_resume_predecessor_progress_m', 0.20)
        self.declare_parameter('coordinated_resume_follow_update_guard_sec', 2.5)
        self.declare_parameter('coordinated_resume_pending_log_period_sec', 2.0)
        self.declare_parameter('physical_recovery_continuation_enabled', True)
        self.declare_parameter('physical_recovery_continuation_timeout_sec', 150.0)
        self.declare_parameter('physical_recovery_resume_confirmation_sec', 1.5)
        self.declare_parameter(
            'unsafe_navigation_states',
            [
                'RECOVERING',
                'RESUME_WAIT',
                'RESUME_STABILIZING',
                'RESUME_WARMUP',
                'PHYSICAL_RECOVERY_HOLD',
                'FRONT_OBSTACLE_HOLD',
                'ESCAPE_CHECK',
                'ESCAPING',
                'ESCAPE_PLANNING',
                'ESCAPE_ALIGNING',
                'SYNC_WAIT',
                'LOCALIZATION_FAILED',
                'STUCK_HOLD',
            ],
        )

        self.robot_ids = self._string_list('robot_ids')
        if len(self.robot_ids) < 2:
            raise RuntimeError('F2 column formation requires at least two robots')
        if len(set(self.robot_ids)) != len(self.robot_ids):
            raise RuntimeError('robot_ids contains duplicate entries')

        self.global_frame = (
            str(self.get_parameter('global_frame').value).strip() or 'map'
        )
        self.router_action_name = str(
            self.get_parameter('router_action_name').value
        ).strip()
        self.default_spacing_m = max(
            0.1, float(self.get_parameter('default_spacing_m').value)
        )
        # V6.7.1 compatibility guard: older fleet_foundation YAML/launch files can
        # still inject minimum_spacing_m=0.70 even though V6.7 deliberately uses
        # a hidden 0.60 m formation spacing. Preserve any stricter/lower configured
        # minimum below 0.50 m, but never allow a legacy value above 0.50 m to
        # invalidate the V6.7 spacing contract.
        self.configured_minimum_spacing_m = max(
            0.1, float(self.get_parameter('minimum_spacing_m').value)
        )
        self.minimum_spacing_m = min(
            self.configured_minimum_spacing_m,
            0.40,
        )
        self.maximum_spacing_m = max(
            self.minimum_spacing_m,
            float(self.get_parameter('maximum_spacing_m').value),
        )
        self.control_period = 1.0 / max(
            0.2, float(self.get_parameter('control_hz').value)
        )
        self.router_wait_timeout_sec = max(
            0.5, float(self.get_parameter('router_wait_timeout_sec').value)
        )
        self.mode_service_timeout_sec = max(
            0.5, float(self.get_parameter('mode_service_timeout_sec').value)
        )
        self.leader_goal_timeout_sec = max(
            30.0, float(self.get_parameter('leader_goal_timeout_sec').value)
        )
        self.leader_pose_accept_position_m = max(
            0.05,
            float(self.get_parameter('leader_pose_accept_position_m').value),
        )
        self.leader_pose_accept_yaw_rad = max(
            0.05,
            float(self.get_parameter('leader_pose_accept_yaw_rad').value),
        )
        self.leader_pose_accept_stable_sec = max(
            0.25,
            float(self.get_parameter('leader_pose_accept_stable_sec').value),
        )
        self.leader_no_progress_timeout_sec = max(
            10.0,
            float(self.get_parameter('leader_no_progress_timeout_sec').value),
        )
        self.leader_progress_improvement_m = max(
            0.01,
            float(self.get_parameter('leader_progress_improvement_m').value),
        )
        self.leader_cancel_result_grace_sec = max(
            0.5,
            float(self.get_parameter('leader_cancel_result_grace_sec').value),
        )
        self.internal_cancel_ack_timeout_sec = max(
            0.25,
            float(self.get_parameter('internal_cancel_ack_timeout_sec').value),
        )
        self.final_slot_timeout_sec = max(
            10.0, float(self.get_parameter('final_slot_timeout_sec').value)
        )
        self.goal_accept_timeout_sec = max(
            1.0, float(self.get_parameter('goal_accept_timeout_sec').value)
        )
        self.leader_abort_retry_count = max(
            0, int(self.get_parameter('leader_abort_retry_count').value)
        )
        self.leader_abort_retry_backoff_sec = max(
            0.5,
            float(self.get_parameter('leader_abort_retry_backoff_sec').value),
        )
        self.leader_retry_ready_timeout_sec = max(
            2.0,
            float(self.get_parameter('leader_retry_ready_timeout_sec').value),
        )
        self.leader_retry_hold_followers = bool(
            self.get_parameter('leader_retry_hold_followers').value
        )
        self.follower_finalization_retry_count = max(
            0,
            int(self.get_parameter('follower_finalization_retry_count').value),
        )
        self.follower_retry_backoff_sec = max(
            0.5,
            float(self.get_parameter('follower_retry_backoff_sec').value),
        )
        self.follower_retry_ready_timeout_sec = max(
            2.0,
            float(self.get_parameter('follower_retry_ready_timeout_sec').value),
        )
        self.pre_slot_distance_m = max(
            0.10, float(self.get_parameter('pre_slot_distance_m').value)
        )
        self.pre_slot_min_distance_m = min(
            self.pre_slot_distance_m,
            max(0.05, float(self.get_parameter('pre_slot_min_distance_m').value)),
        )
        self.pre_slot_clearance_m = max(
            0.20, float(self.get_parameter('pre_slot_clearance_m').value)
        )
        self.pre_slot_distance_step_m = max(
            0.01, float(self.get_parameter('pre_slot_distance_step_m').value)
        )
        self.pre_slot_max_approach_angle_rad = min(
            math.pi - 0.05,
            max(0.20, float(self.get_parameter('pre_slot_max_approach_angle_rad').value)),
        )
        self.pre_slot_heading_alignment_enabled = bool(
            self.get_parameter('pre_slot_heading_alignment_enabled').value
        )
        self.pre_slot_heading_alignment_timeout_sec = max(
            10.0,
            float(self.get_parameter('pre_slot_heading_alignment_timeout_sec').value),
        )
        self.pre_slot_heading_alignment_yaw_tolerance_rad = min(
            0.40,
            max(
                0.05,
                float(
                    self.get_parameter(
                        'pre_slot_heading_alignment_yaw_tolerance_rad'
                    ).value
                ),
            ),
        )
        self.strict_finalization_after_handoff_v6_7 = bool(
            self.get_parameter('strict_finalization_after_handoff_v6_7').value
        )
        self.pre_slot_timeout_sec = max(
            10.0, float(self.get_parameter('pre_slot_timeout_sec').value)
        )
        self.follower_no_progress_timeout_sec = max(
            5.0,
            float(self.get_parameter('follower_no_progress_timeout_sec').value),
        )
        self.follower_progress_improvement_m = max(
            0.01,
            float(self.get_parameter('follower_progress_improvement_m').value),
        )
        self.follower_cancel_result_grace_sec = max(
            0.5,
            float(self.get_parameter('follower_cancel_result_grace_sec').value),
        )
        self.finalization_settle_sec = max(
            0.0, float(self.get_parameter('finalization_settle_sec').value)
        )
        self.finalization_handoff_enabled = bool(
            self.get_parameter('finalization_handoff_enabled').value
        )
        self.finalization_handoff_timeout_sec = max(
            0.0,
            float(self.get_parameter('finalization_handoff_timeout_sec').value),
        )
        self.finalization_handoff_stable_sec = max(
            0.0,
            float(self.get_parameter('finalization_handoff_stable_sec').value),
        )
        self.finalization_handoff_min_clearance_fraction = min(
            1.0,
            max(
                0.25,
                float(
                    self.get_parameter(
                        'finalization_handoff_min_clearance_fraction'
                    ).value
                ),
            ),
        )
        self.finalization_handoff_min_longitudinal_m = max(
            0.0,
            float(
                self.get_parameter(
                    'finalization_handoff_min_longitudinal_m'
                ).value
            ),
        )
        self.finalization_handoff_max_lateral_m = max(
            0.10,
            float(
                self.get_parameter('finalization_handoff_max_lateral_m').value
            ),
        )
        self.follower_pose_accept_position_m = max(
            0.03,
            float(self.get_parameter('follower_pose_accept_position_m').value),
        )
        self.follower_pose_accept_yaw_rad = max(
            0.05,
            float(self.get_parameter('follower_pose_accept_yaw_rad').value),
        )
        self.follower_update_min_interval_sec = max(
            1.0,
            float(self.get_parameter('follower_update_min_interval_sec').value),
        )
        self.follower_update_distance_m = max(
            0.10, float(self.get_parameter('follower_update_distance_m').value)
        )
        self.follower_update_yaw_rad = max(
            0.10, float(self.get_parameter('follower_update_yaw_rad').value)
        )
        self.follower_updates_per_cycle = max(
            1, int(self.get_parameter('follower_updates_per_cycle').value)
        )
        self.coupled_column_enabled = bool(
            self.get_parameter('coupled_column_enabled').value
        )
        self.coupled_acquisition_distance_m = max(
            self.default_spacing_m * 2.0,
            float(self.get_parameter('coupled_acquisition_distance_m').value),
        )
        self.coupled_initial_preview_m = max(
            0.15,
            float(self.get_parameter('coupled_initial_preview_m').value),
        )
        self.coupled_trajectory_sample_distance_m = max(
            0.02,
            float(
                self.get_parameter('coupled_trajectory_sample_distance_m').value
            ),
        )
        self.coupled_update_min_interval_sec = max(
            0.75,
            float(self.get_parameter('coupled_update_min_interval_sec').value),
        )
        self.coupled_update_distance_m = max(
            0.08,
            float(self.get_parameter('coupled_update_distance_m').value),
        )
        self.coupled_update_yaw_rad = max(
            0.08,
            float(self.get_parameter('coupled_update_yaw_rad').value),
        )
        self.coupled_updates_per_cycle = max(
            1, int(self.get_parameter('coupled_updates_per_cycle').value)
        )
        self.coupled_spacing_governor_enabled = bool(
            self.get_parameter('coupled_spacing_governor_enabled').value
        )
        self.coupled_spacing_governor_start_fraction = min(
            1.0,
            max(
                0.0,
                float(
                    self.get_parameter(
                        'coupled_spacing_governor_start_fraction'
                    ).value
                ),
            ),
        )
        self.coupled_spacing_deadband_m = max(
            0.05,
            float(self.get_parameter('coupled_spacing_deadband_m').value),
        )
        self.coupled_spacing_hard_error_m = max(
            self.coupled_spacing_deadband_m + 0.10,
            float(self.get_parameter('coupled_spacing_hard_error_m').value),
        )
        self.coupled_min_speed_percent = min(
            100.0,
            max(
                10.0,
                float(self.get_parameter('coupled_min_speed_percent').value),
            ),
        )
        self.sequential_release_fraction_v6_6 = min(
            1.10,
            max(
                0.50,
                float(self.get_parameter('sequential_release_fraction_v6_6').value),
            ),
        )
        self.sequential_min_release_distance_m_v6_6 = max(
            0.20,
            float(
                self.get_parameter('sequential_min_release_distance_m_v6_6').value
            ),
        )
        self.sequential_spacing_governor_enabled = bool(
            self.get_parameter('sequential_spacing_governor_enabled').value
        )
        self.sequential_spacing_deadband_m = max(
            0.05,
            float(self.get_parameter('sequential_spacing_deadband_m').value),
        )
        self.sequential_spacing_hard_error_m = max(
            self.sequential_spacing_deadband_m + 0.10,
            float(self.get_parameter('sequential_spacing_hard_error_m').value),
        )
        self.sequential_min_speed_percent = min(
            100.0,
            max(
                20.0,
                float(self.get_parameter('sequential_min_speed_percent').value),
            ),
        )
        self.sequential_speed_slew_percent_per_sec = max(
            5.0,
            float(
                self.get_parameter('sequential_speed_slew_percent_per_sec').value
            ),
        )

        self.formation_velocity_governor_v6_9_enabled = bool(
            self.get_parameter('formation_velocity_governor_v6_9_enabled').value
        )
        self.formation_strict_deadband_m_v6_9 = max(
            0.02,
            float(self.get_parameter('formation_strict_deadband_m_v6_9').value),
        )
        self.formation_relaxed_deadband_m_v6_9 = max(
            self.formation_strict_deadband_m_v6_9,
            float(self.get_parameter('formation_relaxed_deadband_m_v6_9').value),
        )
        self.formation_relaxed_hard_error_m_v6_9 = max(
            self.sequential_spacing_hard_error_m,
            float(self.get_parameter('formation_relaxed_hard_error_m_v6_9').value),
        )
        self.formation_lateral_relax_start_m_v6_9 = max(
            0.05,
            float(self.get_parameter('formation_lateral_relax_start_m_v6_9').value),
        )
        self.formation_lateral_relax_full_m_v6_9 = max(
            self.formation_lateral_relax_start_m_v6_9 + 0.05,
            float(self.get_parameter('formation_lateral_relax_full_m_v6_9').value),
        )
        self.formation_heading_relax_start_rad_v6_9 = max(
            0.05,
            float(self.get_parameter('formation_heading_relax_start_rad_v6_9').value),
        )
        self.formation_heading_relax_full_rad_v6_9 = max(
            self.formation_heading_relax_start_rad_v6_9 + 0.10,
            float(self.get_parameter('formation_heading_relax_full_rad_v6_9').value),
        )
        self.formation_relaxed_gain_v6_9 = min(
            1.0,
            max(0.10, float(self.get_parameter('formation_relaxed_gain_v6_9').value)),
        )
        self.formation_max_relative_speed_delta_percent_v6_9 = min(
            80.0,
            max(5.0, float(
                self.get_parameter('formation_max_relative_speed_delta_percent_v6_9').value
            )),
        )
        self.formation_geometry_log_interval_sec_v6_9 = max(
            0.5,
            float(self.get_parameter('formation_geometry_log_interval_sec_v6_9').value),
        )
        self.formation_relaxed_target_extra_m_v6_10 = max(
            0.0,
            float(self.get_parameter('formation_relaxed_target_extra_m_v6_10').value),
        )
        self.formation_severe_gap_error_m_v6_10 = max(
            0.20,
            float(self.get_parameter('formation_severe_gap_error_m_v6_10').value),
        )
        self.formation_severe_catchup_floor_percent_v6_10 = min(
            self.sequential_min_speed_percent,
            max(20.0, float(
                self.get_parameter('formation_severe_catchup_floor_percent_v6_10').value
            )),
        )
        self.formation_severe_gain_v6_10 = min(
            1.5,
            max(0.50, float(self.get_parameter('formation_severe_gain_v6_10').value)),
        )
        self.pre_spin_enabled_v6_10 = bool(
            self.get_parameter('pre_spin_enabled_v6_10').value
        )
        self.pre_spin_sharp_turn_rad_v6_10 = max(
            0.30, float(self.get_parameter('pre_spin_sharp_turn_rad_v6_10').value)
        )
        self.pre_spin_behind_turn_rad_v6_10 = max(
            self.pre_spin_sharp_turn_rad_v6_10,
            float(self.get_parameter('pre_spin_behind_turn_rad_v6_10').value),
        )
        self.pre_spin_close_distance_m_v6_10 = max(
            0.15, float(self.get_parameter('pre_spin_close_distance_m_v6_10').value)
        )
        self.pre_spin_close_turn_rad_v6_10 = max(
            0.15, float(self.get_parameter('pre_spin_close_turn_rad_v6_10').value)
        )
        self.pre_spin_min_translation_m_v6_10 = max(
            0.01, float(self.get_parameter('pre_spin_min_translation_m_v6_10').value)
        )
        self.pre_spin_upstream_pace_percent_v6_10 = min(
            100.0,
            max(20.0, float(
                self.get_parameter('pre_spin_upstream_pace_percent_v6_10').value
            )),
        )
        self.follower_active_target_hold_distance_m_v6_10 = max(
            0.10, float(
                self.get_parameter('follower_active_target_hold_distance_m_v6_10').value
            ),
        )
        self.final_slot_exact_corrections_v6_10 = max(
            0, int(self.get_parameter('final_slot_exact_corrections_v6_10').value)
        )
        self.terminal_router_success_grace_sec_v6_10 = max(
            0.0, float(
                self.get_parameter('terminal_router_success_grace_sec_v6_10').value
            ),
        )
        self.trail_convoy_enabled_v6_11 = bool(
            self.get_parameter('trail_convoy_enabled_v6_11').value
        )
        self.trail_sample_distance_m_v6_11 = max(
            0.02, float(self.get_parameter('trail_sample_distance_m_v6_11').value)
        )
        self.trail_release_distance_m_v6_11 = max(
            0.15, float(self.get_parameter('trail_release_distance_m_v6_11').value)
        )
        self.trail_target_lookahead_m_v6_11 = max(
            0.20, float(self.get_parameter('trail_target_lookahead_m_v6_11').value)
        )
        self.trail_max_segment_m_v6_11 = max(
            self.trail_target_lookahead_m_v6_11,
            float(self.get_parameter('trail_max_segment_m_v6_11').value),
        )
        self.trail_min_target_advance_m_v6_11 = max(
            0.05, float(self.get_parameter('trail_min_target_advance_m_v6_11').value)
        )
        self.trail_strict_deadband_m_v6_11 = max(
            0.02, float(self.get_parameter('trail_strict_deadband_m_v6_11').value)
        )
        self.trail_relaxed_deadband_m_v6_11 = max(
            self.trail_strict_deadband_m_v6_11,
            float(self.get_parameter('trail_relaxed_deadband_m_v6_11').value),
        )
        self.trail_lateral_relax_m_v6_11 = max(
            0.10, float(self.get_parameter('trail_lateral_relax_m_v6_11').value)
        )
        self.trail_severe_gap_error_m_v6_11 = max(
            0.20, float(self.get_parameter('trail_severe_gap_error_m_v6_11').value)
        )
        self.trail_severe_speed_floor_percent_v6_11 = min(
            100.0, max(20.0, float(
                self.get_parameter('trail_severe_speed_floor_percent_v6_11').value
            )),
        )
        self.trail_relative_speed_gain_percent_per_m_v6_11 = max(
            20.0, float(
                self.get_parameter('trail_relative_speed_gain_percent_per_m_v6_11').value
            ),
        )
        self.trail_max_relative_speed_delta_percent_v6_11 = min(
            80.0, max(10.0, float(
                self.get_parameter('trail_max_relative_speed_delta_percent_v6_11').value
            )),
        )
        self.trail_velocity_log_interval_sec_v6_11 = max(
            0.5, float(self.get_parameter('trail_velocity_log_interval_sec_v6_11').value)
        )
        self.trail_spin_enabled_v6_11 = bool(
            self.get_parameter('trail_spin_enabled_v6_11').value
        )
        self.trail_entry_behind_turn_rad_v6_11 = max(
            1.57, float(self.get_parameter('trail_entry_behind_turn_rad_v6_11').value)
        )
        self.trail_sharp_turn_rad_v6_11 = max(
            1.20, float(self.get_parameter('trail_sharp_turn_rad_v6_11').value)
        )
        self.trail_turn_window_m_v6_11 = max(
            0.10, float(self.get_parameter('trail_turn_window_m_v6_11').value)
        )
        self.trail_turn_scan_step_m_v6_11 = max(
            0.02, float(self.get_parameter('trail_turn_scan_step_m_v6_11').value)
        )
        self.trail_turn_arrival_m_v6_11 = max(
            0.08, float(self.get_parameter('trail_turn_arrival_m_v6_11').value)
        )
        self.trail_spin_group_pace_percent_v6_11 = min(
            100.0, max(20.0, float(
                self.get_parameter('trail_spin_group_pace_percent_v6_11').value
            )),
        )
        self.trail_plan_topics_v6_11 = self._string_list('trail_plan_topics_v6_11')
        if len(self.trail_plan_topics_v6_11) != len(self.robot_ids):
            self.get_logger().warning(
                'F2 V6.11 planned-path Spin disabled for leader: '
                'trail_plan_topics_v6_11 count does not match robot_ids'
            )
            self.trail_plan_topics_v6_11 = []
        self.trail_plan_stale_sec_v6_11 = max(
            0.5, float(self.get_parameter('trail_plan_stale_sec_v6_11').value)
        )
        self.trail_plan_spin_lookahead_m_v6_11 = max(
            self.trail_turn_arrival_m_v6_11,
            float(self.get_parameter('trail_plan_spin_lookahead_m_v6_11').value),
        )
        self.trail_final_position_accept_m_v6_11 = max(
            0.10, float(self.get_parameter('trail_final_position_accept_m_v6_11').value)
        )
        self.trail_final_yaw_accept_rad_v6_11 = max(
            0.10, float(self.get_parameter('trail_final_yaw_accept_rad_v6_11').value)
        )
        self.trail_final_timeout_sec_v6_11 = max(
            30.0, float(self.get_parameter('trail_final_timeout_sec_v6_11').value)
        )
        self.trail_final_corrections_v6_11 = max(
            0, int(self.get_parameter('trail_final_corrections_v6_11').value)
        )
        self.shared_master_path_v6_12_enabled = bool(
            self.get_parameter('shared_master_path_v6_12_enabled').value
        )
        self.shared_follow_path_router_action_v6_12 = str(
            self.get_parameter('shared_follow_path_router_action_v6_12').value
        ).strip() or '/omokai/navigation/follow_path'
        self.shared_master_plan_timeout_sec_v6_12 = max(
            3.0, float(self.get_parameter('shared_master_plan_timeout_sec_v6_12').value)
        )
        self.shared_master_planner_id_v6_12 = str(
            self.get_parameter('shared_master_planner_id_v6_12').value
        ).strip()
        self.shared_master_sample_m_v6_12 = max(
            0.02, float(self.get_parameter('shared_master_sample_m_v6_12').value)
        )
        self.shared_backward_extension_extra_m_v6_12 = max(
            0.0, float(self.get_parameter('shared_backward_extension_extra_m_v6_12').value)
        )
        self.shared_acquire_release_m_v6_12 = max(
            self.default_spacing_m,
            float(self.get_parameter('shared_acquire_release_m_v6_12').value),
        )
        self.shared_acquire_hold_percent_v6_12 = min(
            25.0, max(5.0, float(
                self.get_parameter('shared_acquire_hold_percent_v6_12').value
            )),
        )
        self.shared_stage_position_accept_m_v6_12 = max(
            0.10, float(self.get_parameter('shared_stage_position_accept_m_v6_12').value)
        )
        self.shared_stage_yaw_accept_rad_v6_12 = max(
            0.10, float(self.get_parameter('shared_stage_yaw_accept_rad_v6_12').value)
        )
        self.shared_stage_corrections_v6_12 = max(
            0, int(self.get_parameter('shared_stage_corrections_v6_12').value)
        )
        self.shared_spacing_deadband_m_v6_12 = max(
            0.02, float(self.get_parameter('shared_spacing_deadband_m_v6_12').value)
        )
        self.shared_spacing_severe_error_m_v6_12 = max(
            self.shared_spacing_deadband_m_v6_12 + 0.05,
            float(self.get_parameter('shared_spacing_severe_error_m_v6_12').value),
        )
        self.shared_spacing_hard_error_m_v6_12 = max(
            self.shared_spacing_severe_error_m_v6_12 + 0.10,
            float(self.get_parameter('shared_spacing_hard_error_m_v6_12').value),
        )
        self.shared_spacing_gain_percent_per_m_v6_12 = max(
            20.0, float(self.get_parameter('shared_spacing_gain_percent_per_m_v6_12').value)
        )
        self.shared_spacing_normal_floor_percent_v6_12 = min(
            100.0, max(30.0, float(
                self.get_parameter('shared_spacing_normal_floor_percent_v6_12').value
            )),
        )
        self.shared_spacing_severe_floor_percent_v6_12 = min(
            self.shared_spacing_normal_floor_percent_v6_12,
            max(10.0, float(
                self.get_parameter('shared_spacing_severe_floor_percent_v6_12').value
            )),
        )
        self.shared_spacing_hard_floor_percent_v6_12 = min(
            self.shared_spacing_severe_floor_percent_v6_12,
            max(5.0, float(
                self.get_parameter('shared_spacing_hard_floor_percent_v6_12').value
            )),
        )
        self.shared_speed_slew_percent_per_sec_v6_12 = max(
            5.0, float(self.get_parameter('shared_speed_slew_percent_per_sec_v6_12').value)
        )
        self.shared_final_s_tolerance_m_v6_12 = max(
            0.03, float(self.get_parameter('shared_final_s_tolerance_m_v6_12').value)
        )
        self.shared_final_lateral_tolerance_m_v6_12 = max(
            0.05, float(self.get_parameter('shared_final_lateral_tolerance_m_v6_12').value)
        )
        self.shared_final_position_tolerance_m_v6_12 = max(
            0.08, float(self.get_parameter('shared_final_position_tolerance_m_v6_12').value)
        )
        self.shared_final_yaw_tolerance_rad_v6_12 = max(
            0.10, float(self.get_parameter('shared_final_yaw_tolerance_rad_v6_12').value)
        )
        self.shared_final_endpoint_compensation_m_v6_12 = max(
            0.0, float(self.get_parameter('shared_final_endpoint_compensation_m_v6_12').value)
        )
        self.shared_final_corrections_v6_12 = max(
            0, int(self.get_parameter('shared_final_corrections_v6_12').value)
        )
        self.shared_path_retry_count_v6_12 = max(
            0, int(self.get_parameter('shared_path_retry_count_v6_12').value)
        )
        self.shared_path_retry_ready_timeout_sec_v6_12 = max(
            5.0, float(self.get_parameter('shared_path_retry_ready_timeout_sec_v6_12').value)
        )
        self.shared_path_spin_enabled_v6_12 = bool(
            self.get_parameter('shared_path_spin_enabled_v6_12').value
        )
        self.shared_entry_behind_turn_rad_v6_12 = max(
            1.57, float(self.get_parameter('shared_entry_behind_turn_rad_v6_12').value)
        )
        self.shared_corner_turn_rad_v6_12 = max(
            1.20, float(self.get_parameter('shared_corner_turn_rad_v6_12').value)
        )
        self.shared_corner_window_m_v6_12 = max(
            0.10, float(self.get_parameter('shared_corner_window_m_v6_12').value)
        )
        self.shared_corner_arrival_m_v6_12 = max(
            0.08, float(self.get_parameter('shared_corner_arrival_m_v6_12').value)
        )
        self.shared_corner_group_pace_percent_v6_12 = min(
            100.0, max(5.0, float(
                self.get_parameter('shared_corner_group_pace_percent_v6_12').value
            )),
        )
        self.predictive_merge_v6_12_2_enabled = bool(
            self.get_parameter('predictive_merge_v6_12_2_enabled').value
        )
        self.predictive_release_extra_m_v6_12_2 = max(
            0.02, float(self.get_parameter('predictive_release_extra_m_v6_12_2').value)
        )
        self.predictive_nominal_follower_speed_mps_v6_12_2 = max(
            0.08, float(self.get_parameter('predictive_nominal_follower_speed_mps_v6_12_2').value)
        )
        self.predictive_min_eta_speed_mps_v6_12_2 = max(
            0.03, min(
                self.predictive_nominal_follower_speed_mps_v6_12_2,
                float(self.get_parameter('predictive_min_eta_speed_mps_v6_12_2').value),
            ),
        )
        self.predictive_max_path_speed_mps_v6_12_2 = max(
            self.predictive_nominal_follower_speed_mps_v6_12_2,
            float(self.get_parameter('predictive_max_path_speed_mps_v6_12_2').value),
        )
        self.predictive_turn_rate_radps_v6_12_2 = max(
            0.20, float(self.get_parameter('predictive_turn_rate_radps_v6_12_2').value)
        )
        self.predictive_eta_settle_sec_v6_12_2 = max(
            0.0, float(self.get_parameter('predictive_eta_settle_sec_v6_12_2').value)
        )
        self.predictive_horizon_sec_v6_12_2 = max(
            2.0, float(self.get_parameter('predictive_horizon_sec_v6_12_2').value)
        )
        self.predictive_path_lateral_accept_m_v6_12_2 = max(
            0.20, float(self.get_parameter('predictive_path_lateral_accept_m_v6_12_2').value)
        )
        self.predictive_path_heading_accept_rad_v6_12_2 = max(
            0.20, float(self.get_parameter('predictive_path_heading_accept_rad_v6_12_2').value)
        )
        self.predictive_min_gap_m_v6_12_2 = max(
            0.10, float(self.get_parameter('predictive_min_gap_m_v6_12_2').value)
        )
        self.predictive_gap_accept_extra_m_v6_12_2 = max(
            0.10, float(self.get_parameter('predictive_gap_accept_extra_m_v6_12_2').value)
        )
        self.predictive_soft_gap_extra_m_v6_12_2 = max(
            0.03, float(self.get_parameter('predictive_soft_gap_extra_m_v6_12_2').value)
        )
        self.predictive_hard_gap_extra_m_v6_12_2 = max(
            self.predictive_soft_gap_extra_m_v6_12_2 + 0.10,
            float(self.get_parameter('predictive_hard_gap_extra_m_v6_12_2').value),
        )
        self.predictive_min_rolling_percent_v6_12_2 = min(
            45.0, max(8.0, float(
                self.get_parameter('predictive_min_rolling_percent_v6_12_2').value
            )),
        )
        self.predictive_upstream_slew_percent_per_sec_v6_12_2 = max(
            4.0, float(self.get_parameter('predictive_upstream_slew_percent_per_sec_v6_12_2').value)
        )
        self.predictive_true_hold_confirm_sec_v6_12_2 = max(
            0.5, float(self.get_parameter('predictive_true_hold_confirm_sec_v6_12_2').value)
        )
        self.predictive_true_hold_safe_extra_m_v6_12_2 = max(
            0.0, float(self.get_parameter('predictive_true_hold_safe_extra_m_v6_12_2').value)
        )
        self.predictive_pause_confirm_timeout_sec_v6_12_2 = max(
            3.0, float(self.get_parameter('predictive_pause_confirm_timeout_sec_v6_12_2').value)
        )
        self.predictive_resume_confirm_timeout_sec_v6_12_2 = max(
            3.0, float(self.get_parameter('predictive_resume_confirm_timeout_sec_v6_12_2').value)
        )
        self.predictive_merge_log_interval_sec_v6_12_2 = max(
            0.25, float(self.get_parameter('predictive_merge_log_interval_sec_v6_12_2').value)
        )
        self.continuous_formation_v7_1_enabled = bool(self.get_parameter('continuous_formation_v7_1_enabled').value)
        self.continuous_formation_control_period_v7_1 = 1.0 / max(5.0, float(self.get_parameter('continuous_formation_control_hz_v7_1').value))
        default_shape_v7_1 = str(self.get_parameter('continuous_formation_default_shape_v7_1').value).strip().upper()
        self.continuous_formation_default_shape_v7_1 = default_shape_v7_1 if default_shape_v7_1 in {'COLUMN', 'WEDGE'} else 'COLUMN'
        self.continuous_formation_shape_request_topic_v7_1 = str(self.get_parameter('continuous_formation_shape_request_topic_v7_1').value).strip() or '/omokai/fleet/formation/shape_request'
        self.continuous_formation_target_topic_template_v7_1 = str(self.get_parameter('continuous_formation_target_topic_template_v7_1').value).strip() or '/omokai/fleet/formation/{robot_id}/target'
        self.continuous_formation_owner_topic_template_v7_1 = str(self.get_parameter('continuous_formation_owner_topic_template_v7_1').value).strip() or '/omokai/fleet/formation/{robot_id}/owner'
        self.continuous_formation_history_sample_m_v7_1 = max(0.005, float(self.get_parameter('continuous_formation_history_sample_m_v7_1').value))
        self.continuous_formation_history_max_m_v7_1 = max(2.0, float(self.get_parameter('continuous_formation_history_max_m_v7_1').value))
        self.continuous_formation_acquisition_distance_m_v7_1 = max(0.25, float(self.get_parameter('continuous_formation_acquisition_distance_m_v7_1').value))
        self.continuous_formation_target_slew_mps_v7_1 = max(0.10, float(self.get_parameter('continuous_formation_target_slew_mps_v7_1').value))
        self.continuous_formation_target_yaw_slew_radps_v7_1 = max(0.30, float(self.get_parameter('continuous_formation_target_yaw_slew_radps_v7_1').value))
        self.continuous_formation_good_error_m_v7_1 = max(0.02, float(self.get_parameter('continuous_formation_good_error_m_v7_1').value))
        self.continuous_formation_soft_error_m_v7_1 = max(self.continuous_formation_good_error_m_v7_1 + 0.02, float(self.get_parameter('continuous_formation_soft_error_m_v7_1').value))
        self.continuous_formation_hard_error_m_v7_1 = max(self.continuous_formation_soft_error_m_v7_1 + 0.10, float(self.get_parameter('continuous_formation_hard_error_m_v7_1').value))
        self.continuous_formation_min_leader_percent_v7_1 = min(60.0, max(10.0, float(self.get_parameter('continuous_formation_min_leader_percent_v7_1').value)))
        self.continuous_formation_leader_slew_percent_per_sec_v7_1 = max(5.0, float(self.get_parameter('continuous_formation_leader_slew_percent_per_sec_v7_1').value))
        self.continuous_formation_true_hold_error_m_v7_1 = max(self.continuous_formation_hard_error_m_v7_1 + 0.10, float(self.get_parameter('continuous_formation_true_hold_error_m_v7_1').value))
        self.continuous_formation_true_hold_confirm_sec_v7_1 = max(0.50, float(self.get_parameter('continuous_formation_true_hold_confirm_sec_v7_1').value))
        self.continuous_formation_true_hold_release_m_v7_1 = max(self.continuous_formation_soft_error_m_v7_1, min(self.continuous_formation_true_hold_error_m_v7_1 - 0.05, float(self.get_parameter('continuous_formation_true_hold_release_m_v7_1').value)))
        self.continuous_formation_true_hold_startup_grace_sec_v7_1 = max(0.0, float(self.get_parameter('continuous_formation_true_hold_startup_grace_sec_v7_1').value))
        self.continuous_formation_finalization_radius_m_v7_1 = max(0.20, float(self.get_parameter('continuous_formation_finalization_radius_m_v7_1').value))
        self.continuous_formation_final_position_tolerance_m_v7_1 = max(0.06, float(self.get_parameter('continuous_formation_final_position_tolerance_m_v7_1').value))
        self.continuous_formation_final_stable_sec_v7_1 = max(0.25, float(self.get_parameter('continuous_formation_final_stable_sec_v7_1').value))
        self.continuous_formation_final_timeout_sec_v7_1 = max(20.0, float(self.get_parameter('continuous_formation_final_timeout_sec_v7_1').value))
        self.continuous_formation_pose_missing_timeout_sec_v7_1 = max(0.5, float(self.get_parameter('continuous_formation_pose_missing_timeout_sec_v7_1').value))
        self.continuous_formation_log_interval_sec_v7_1 = max(0.25, float(self.get_parameter('continuous_formation_log_interval_sec_v7_1').value))

        self.terminal_router_drain_timeout_sec = max(
            2.0,
            float(self.get_parameter('terminal_router_drain_timeout_sec').value),
        )
        self.terminal_router_drain_poll_sec = min(
            0.50,
            max(
                0.02,
                float(self.get_parameter('terminal_router_drain_poll_sec').value),
            ),
        )
        self.coupled_speed_limit_topics = self._string_list(
            'coupled_speed_limit_topics'
        )
        if len(self.coupled_speed_limit_topics) != len(self.robot_ids):
            self.get_logger().warning(
                'F2 coupled spacing governor disabled: coupled_speed_limit_topics '
                f'has {len(self.coupled_speed_limit_topics)} entries but '
                f'{len(self.robot_ids)} robots are configured.'
            )
            self.coupled_spacing_governor_enabled = False
        self.follower_update_skip_navigation_states = {
            value.upper()
            for value in self._string_list(
                'follower_update_skip_navigation_states'
            )
        }
        self.motion_heading_distance_m = max(
            0.01, float(self.get_parameter('motion_heading_distance_m').value)
        )
        self.departure_release_fraction = min(
            1.25,
            max(
                0.25,
                float(self.get_parameter('departure_release_fraction').value),
            ),
        )
        self.minimum_departure_release_m = max(
            0.20,
            float(self.get_parameter('minimum_departure_release_m').value),
        )
        self.hold_resume_confirmation_sec = max(
            0.0,
            float(self.get_parameter('hold_resume_confirmation_sec').value),
        )
        self.atomic_pause_resume_enabled = bool(
            self.get_parameter('atomic_pause_resume_enabled').value
        )
        self.atomic_resume_collective_stable_sec = max(
            0.25,
            float(
                self.get_parameter(
                    'atomic_resume_collective_stable_sec'
                ).value
            ),
        )
        self.atomic_resume_pending_log_period_sec = max(
            0.5,
            float(
                self.get_parameter(
                    'atomic_resume_pending_log_period_sec'
                ).value
            ),
        )
        self.atomic_resume_near_goal_position_m = max(
            0.05,
            float(
                self.get_parameter(
                    'atomic_resume_near_goal_position_m'
                ).value
            ),
        )
        self.atomic_resume_near_goal_yaw_rad = max(
            0.05,
            float(
                self.get_parameter(
                    'atomic_resume_near_goal_yaw_rad'
                ).value
            ),
        )
        self.fleet_resume_transaction_enabled = bool(
            self.get_parameter('fleet_resume_transaction_enabled').value
        )
        self.fleet_resume_command_topic_template = str(
            self.get_parameter(
                'fleet_resume_command_topic_template'
            ).value
        ).strip()
        self.fleet_resume_state_topic_template = str(
            self.get_parameter(
                'fleet_resume_state_topic_template'
            ).value
        ).strip()
        self.fleet_resume_prepare_ack_timeout_sec = max(
            1.0,
            float(
                self.get_parameter(
                    'fleet_resume_prepare_ack_timeout_sec'
                ).value
            ),
        )
        self.fleet_resume_ready_timeout_sec = max(
            3.0,
            float(
                self.get_parameter(
                    'fleet_resume_ready_timeout_sec'
                ).value
            ),
        )
        self.fleet_resume_ramp_timeout_sec = max(
            5.0,
            float(
                self.get_parameter(
                    'fleet_resume_ramp_timeout_sec'
                ).value
            ),
        )
        self.fleet_operator_pause_timeout_sec = max(
            3.0,
            float(
                self.get_parameter(
                    'fleet_operator_pause_timeout_sec'
                ).value
            ),
        )
        self.fleet_normal_resume_stable_sec = max(
            0.5,
            float(
                self.get_parameter(
                    'fleet_normal_resume_stable_sec'
                ).value
            ),
        )
        self.fleet_normal_resume_start_timeout_sec = max(
            3.0,
            float(
                self.get_parameter(
                    'fleet_normal_resume_start_timeout_sec'
                ).value
            ),
        )
        self.fleet_normal_resume_abort_on_warning = bool(
            self.get_parameter(
                'fleet_normal_resume_abort_on_warning'
            ).value
        )
        # V2 staged head-to-tail coordination is intentionally disabled.
        # The parameter remains declared for launch-file compatibility only.
        self.coordinated_pause_resume_enabled = False
        self.coordinated_pause_inter_robot_settle_sec = max(
            0.0,
            float(
                self.get_parameter(
                    'coordinated_pause_inter_robot_settle_sec'
                ).value
            ),
        )
        self.coordinated_resume_predecessor_stable_sec = max(
            0.25,
            float(
                self.get_parameter(
                    'coordinated_resume_predecessor_stable_sec'
                ).value
            ),
        )
        self.coordinated_resume_predecessor_progress_m = max(
            0.0,
            float(
                self.get_parameter(
                    'coordinated_resume_predecessor_progress_m'
                ).value
            ),
        )
        self.coordinated_resume_follow_update_guard_sec = max(
            0.0,
            float(
                self.get_parameter(
                    'coordinated_resume_follow_update_guard_sec'
                ).value
            ),
        )
        self.coordinated_resume_pending_log_period_sec = max(
            0.5,
            float(
                self.get_parameter(
                    'coordinated_resume_pending_log_period_sec'
                ).value
            ),
        )
        self.physical_recovery_continuation_enabled = bool(
            self.get_parameter('physical_recovery_continuation_enabled').value
        )
        self.physical_recovery_continuation_timeout_sec = max(
            15.0,
            float(
                self.get_parameter(
                    'physical_recovery_continuation_timeout_sec'
                ).value
            ),
        )
        self.physical_recovery_resume_confirmation_sec = max(
            0.0,
            float(
                self.get_parameter(
                    'physical_recovery_resume_confirmation_sec'
                ).value
            ),
        )
        self.unsafe_navigation_states = {
            value.upper() for value in self._string_list('unsafe_navigation_states')
        }
        # V6.4: Non-terminal router lifecycle states that may legitimately
        # appear inside a preserved-front Fleet resume transaction. The front
        # action remains authoritative while router/localization/physical
        # recovery completes, including cohort-scoped SYNC_WAIT.
        self.operator_resume_recovery_hold_states = {
            'RESUME_WAIT',
            'RESUMING',
            'RESUME_STABILIZING',
            'RESUME_WARMUP',
            'RECOVERING',
            'PHYSICAL_RECOVERY_HOLD',
            'FRONT_OBSTACLE_HOLD',
            'ESCAPE_CHECK',
            'ESCAPING',
            'ESCAPE_PLANNING',
            'ESCAPE_ALIGNING',
            'SYNC_WAIT',
        }
        self.operator_resume_terminal_navigation_states = {
            'LOCALIZATION_FAILED',
            'STUCK_HOLD',
            'ERROR',
            'ABORTED',
            'CANCELED',
            'RESUME_REJECTED',
        }

        retained_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        fleet_command_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.router_client = ActionClient(
            self,
            NavigateToPose,
            self.router_action_name,
            callback_group=self.callback_group,
        )
        self.shared_follow_path_router_client_v6_12 = ActionClient(
            self,
            FollowPath,
            self.shared_follow_path_router_action_v6_12,
            callback_group=self.callback_group,
        )
        self.shared_compute_path_clients_v6_12 = {
            'robot_1': ActionClient(
                self, ComputePathToPose, '/robot_1/compute_path_to_pose',
                callback_group=self.callback_group,
            ),
            'robot_2': ActionClient(
                self, ComputePathToPose, '/omokai_tb3_rgbd1/compute_path_to_pose',
                callback_group=self.callback_group,
            ),
            'robot_3': ActionClient(
                self, ComputePathToPose, '/omokai_tb3_rgbd2/compute_path_to_pose',
                callback_group=self.callback_group,
            ),
        }
        self.set_mode_client = self.create_client(
            SetFleetMode,
            str(self.get_parameter('set_mode_service').value),
            callback_group=self.callback_group,
        )
        self.fleet_cancel_client = self.create_client(
            Trigger,
            str(self.get_parameter('fleet_cancel_service').value),
            callback_group=self.callback_group,
        )

        self.pause_pub = self.create_publisher(
            String,
            str(self.get_parameter('pause_request_topic').value),
            10,
        )
        self.resume_pub = self.create_publisher(
            String,
            str(self.get_parameter('resume_request_topic').value),
            10,
        )
        self.cancel_pub = self.create_publisher(
            String,
            str(self.get_parameter('cancel_request_topic').value),
            10,
        )
        self.coupled_speed_limit_publishers = {}
        if (
            self.coupled_spacing_governor_enabled
            or self.sequential_spacing_governor_enabled
        ):
            self.coupled_speed_limit_publishers = {
                robot_id: self.create_publisher(
                    SpeedLimit,
                    self.coupled_speed_limit_topics[index],
                    10,
                )
                for index, robot_id in enumerate(self.robot_ids)
            }
        self.status_pub = self.create_publisher(
            String, '/omokai/fleet/column/status_json', retained_qos
        )
        self.targets_pub = self.create_publisher(
            PoseArray, '/omokai/fleet/column/targets', retained_qos
        )

        self.continuous_formation_target_publishers_v7_1 = {
            robot_id: self.create_publisher(
                PoseStamped,
                self.continuous_formation_target_topic_template_v7_1.format(robot_id=robot_id),
                retained_qos,
            )
            for robot_id in self.robot_ids
        }
        self.continuous_formation_owner_publishers_v7_1 = {
            robot_id: self.create_publisher(
                String,
                self.continuous_formation_owner_topic_template_v7_1.format(robot_id=robot_id),
                retained_qos,
            )
            for robot_id in self.robot_ids
        }

        self.continuous_formation_selected_leader_publisher_v7_1 = (
            self.create_publisher(
                String,
                str(
                    self.get_parameter(
                        'continuous_formation_selected_leader_topic_v7_1'
                    ).value
                ).strip()
                or '/omokai/fleet/formation/selected_leader',
                retained_qos,
            )
        )

        self.continuous_formation_shape_subscription_v7_1 = self.create_subscription(
            String,
            self.continuous_formation_shape_request_topic_v7_1,
            self._continuous_formation_shape_request_cb_v7_1,
            retained_qos,
            callback_group=self.callback_group,
        )

        self.fleet_subscription = self.create_subscription(
            FleetState,
            str(self.get_parameter('fleet_state_topic').value),
            self._fleet_state_cb,
            retained_qos,
            callback_group=self.callback_group,
        )
        self.trail_plan_subscriptions_v6_11 = [
            self.create_subscription(
                NavPath,
                topic,
                lambda message, current_robot=robot_id:
                self._trail_plan_cb_v6_11(current_robot, message),
                10,
                callback_group=self.callback_group,
            )
            for robot_id, topic in zip(
                self.robot_ids, self.trail_plan_topics_v6_11
            )
        ]
        self.physical_ready_subscriptions = [
            self.create_subscription(
                Bool,
                f'/omokai/{robot_id}/physical_stability/ready',
                lambda message, current_robot=robot_id:
                self._physical_ready_cb(current_robot, message),
                retained_qos,
                callback_group=self.callback_group,
            )
            for robot_id in self.robot_ids
        ]
        self.physical_state_subscriptions = [
            self.create_subscription(
                String,
                f'/omokai/{robot_id}/physical_stability/state',
                lambda message, current_robot=robot_id:
                self._physical_state_cb(current_robot, message),
                retained_qos,
                callback_group=self.callback_group,
            )
            for robot_id in self.robot_ids
        ]
        self.fleet_resume_command_publishers = {
            robot_id: self.create_publisher(
                String,
                self.fleet_resume_command_topic_template.format(
                    robot_id=robot_id
                ),
                fleet_command_qos,
            )
            for robot_id in self.robot_ids
        }
        self.fleet_resume_state_subscriptions = [
            self.create_subscription(
                String,
                self.fleet_resume_state_topic_template.format(
                    robot_id=robot_id
                ),
                lambda message, current_robot=robot_id:
                self._fleet_resume_gate_state_cb(current_robot, message),
                retained_qos,
                callback_group=self.callback_group,
            )
            for robot_id in self.robot_ids
        ]
        # OMOKAI_F2_HYBRID_V1_12_YAW_ONLY_FROZEN_TRAIL_POSITION
        self.hybrid_terminal_yaw_only_pub_v1_12 = self.create_publisher(
            Bool,
            '/omokai/fleet/formation/hybrid_terminal_yaw_only_v1_12',
            10,
        )
        # OMOKAI_F2_HYBRID_V1_13_SYNCHRONIZED_YAW_RECOVERY_AWARE_NAV2_REJOIN
        # OMOKAI_F2_HYBRID_V1_14_TRUE_IN_PLACE_TERMINAL_TRIGGER
        # OMOKAI_F2_HYBRID_V1_15_IMMEDIATE_TRUE_IN_PLACE_DIRECT_R1_YAW_MIRROR
        self.hybrid_v1_13_rejoin_active_pub = self.create_publisher(
            Bool,
            '/omokai/fleet/formation/obstacle_rejoin_active_v1_13',
            10,
        )
        # OMOKAI_F2_HYBRID_V1_16_PRETERMINAL_SLOT_BARRIER_PROACTIVE_REJOIN
        self.hybrid_v1_16_preterminal_slot_pub = self.create_publisher(
            Bool,
            '/omokai/fleet/formation/preterminal_slot_settle_v1_16',
            10,
        )
        # OMOKAI_F2_HYBRID_V1_17_NATURAL_MOVING_TERMINAL_SYNC
        self.hybrid_v1_17_moving_terminal_pub = self.create_publisher(
            Bool,
            '/omokai/fleet/formation/hybrid_moving_terminal_sync_v1_17',
            10,
        )
        self.hybrid_v1_13_pairwise_status: Dict[
            str, Tuple[str, float, float, float, float]
        ] = {
            robot_id: ('WAIT', math.inf, math.inf, math.inf, 0.0)
            for robot_id in self.robot_ids
        }
        self.hybrid_v1_13_rejoin_attempts: Dict[str, int] = {
            robot_id: 0 for robot_id in self.robot_ids
        }
        self.hybrid_v1_13_rejoin_cooldown_until: Dict[str, float] = {
            robot_id: 0.0 for robot_id in self.robot_ids
        }
        # OMOKAI_STAGE2K_P1_1_ROLE_GENERIC_PAIRWISE_STATUS
        #
        # Subscribe to pairwise state for every physical robot because
        # selected-leader roles are dynamic:
        #
        #   R1 leader -> R2, R3 are followers
        #   R2 leader -> R1, R3 are followers
        #   R3 leader -> R1, R2 are followers
        #
        # The readiness helper itself evaluates only order[1:], so the
        # currently selected leader is naturally excluded.
        self.hybrid_v1_13_pairwise_subscriptions = [
            self.create_subscription(
                Vector3Stamped,
                f'/omokai/fleet/formation/{robot_id}/pairwise_status',
                lambda msg, rid=robot_id: self._continuous_formation_pairwise_status_cb_v1_13(rid, msg),
                20,
                callback_group=self.callback_group,
            )
            for robot_id in self.robot_ids
        ]
        self.start_service = self.create_service(
            StartColumn,
            '/omokai/fleet/column/start',
            self._start_cb,
            callback_group=self.callback_group,
        )

        self.fleet_message_seen = False
        self.fleet_mode = 'UNKNOWN'
        self.fleet_formation = 'NONE'
        self.fleet_phase = 'UNKNOWN'
        self.fleet_mission_id = ''
        self.fleet_paused = False
        self.all_agents_ready = False
        self.robots: Dict[str, RobotView] = {
            robot_id: RobotView(robot_id=robot_id) for robot_id in self.robot_ids
        }
        self.physical_ready: Dict[str, bool] = {
            robot_id: False for robot_id in self.robot_ids
        }
        self.physical_state: Dict[str, str] = {
            robot_id: 'UNKNOWN' for robot_id in self.robot_ids
        }
        self.fleet_resume_gate_phase: Dict[str, str] = {
            robot_id: 'UNKNOWN' for robot_id in self.robot_ids
        }
        self.fleet_resume_gate_token: Dict[str, str] = {
            robot_id: '' for robot_id in self.robot_ids
        }
        self.fleet_resume_gate_detail: Dict[str, str] = {
            robot_id: '' for robot_id in self.robot_ids
        }

        self.continuous_formation_requested_shape_v7_1 = self.continuous_formation_default_shape_v7_1
        self.continuous_formation_active_shape_v7_1 = self.continuous_formation_default_shape_v7_1
        self.continuous_formation_histories_v7_1: Dict[str, List[Tuple[float, Pose]]] = {robot_id: [] for robot_id in self.robot_ids}
        self.continuous_formation_history_lengths_v7_1: Dict[str, float] = {robot_id: 0.0 for robot_id in self.robot_ids}
        self.continuous_formation_initial_relative_v7_1: Dict[str, Tuple[float, float]] = {}
        self.continuous_formation_last_targets_v7_1: Dict[str, PoseStamped] = {}
        self.continuous_formation_last_target_wall_v7_1: Dict[str, float] = {}
        self.continuous_formation_follower_errors_v7_1: Dict[str, Optional[float]] = {}
        self.continuous_formation_pose_missing_since_v7_1: Dict[str, Optional[float]] = {robot_id: None for robot_id in self.robot_ids}
        self.continuous_formation_hold_robots_v7_1: Set[str] = set()
        self.continuous_formation_hold_reason_v7_1 = ''
        self.continuous_formation_hold_candidate_since_v7_1: Optional[float] = None
        self.continuous_formation_last_log_wall_v7_1 = 0.0
        self.continuous_formation_last_owner_v7_1: Dict[str, str] = {robot_id: 'NAV2' for robot_id in self.robot_ids}

        self.active = False
        self.phase = 'IDLE'
        self.detail = 'F2 column coordinator waiting for a start request'
        self.mission_id = ''
        self.leader_robot = ''
        self.ordered_robots: List[str] = []
        self.spacing_m = self.default_spacing_m
        self.leader_goal: Optional[PoseStamped] = None
        self.last_error = ''
        self.started_wall = 0.0
        self.completed_wall = 0.0
        self.ownership_confirmed = False
        self.cancel_event = threading.Event()
        self.worker: Optional[threading.Thread] = None

        self.goal_generation: Dict[str, int] = {
            robot_id: 0 for robot_id in self.robot_ids
        }
        self.active_goal_robots: Set[str] = set()
        # Front-action ownership. current_tickets remains the authoritative
        # Fleet view of the complete router actions. V6 does not terminalize or
        # recreate them during Fleet pause/resume; it uses the router's existing
        # operator pause/resume topics and observes the retained per-robot state.
        self.current_tickets: Dict[str, GoalTicket] = {}
        # Legacy route-style containers remain for source compatibility and must
        # stay empty in V6's user Fleet pause/resume path.
        self.route_style_paused_tickets: Dict[str, GoalTicket] = {}
        self.route_style_pause_failures: Dict[str, str] = {}
        self.fleet_front_pause_active = False
        self.fleet_front_resume_clear_since_wall: Optional[float] = None
        self.fleet_front_pause_cycle = 0
        self.fleet_operator_pause_cohort: List[str] = []
        # Robots already stopped by an F2 non-user hold are not members of the
        # user operator pause/resume transaction. They remain held by F2.
        self.fleet_operator_passive_holds: Set[str] = set()
        self.fleet_operator_pause_tickets: Dict[str, GoalTicket] = {}
        self.fleet_operator_pause_requested: Set[str] = set()
        self.fleet_operator_paused_robots: Set[str] = set()
        self.fleet_operator_pause_started_wall: Optional[float] = None
        self.fleet_operator_pause_failures: Dict[str, str] = {}
        self.fleet_operator_resumed_robots: Set[str] = set()
        self.mission_terminalized = False
        # Coordinated pause is tail -> head. Coordinated resume is head -> tail.
        # These fields are owned only by F2 and never alter the shared router.
        self.coordinated_pause_order: List[str] = []
        self.coordinated_pause_index = 0
        self.coordinated_pause_terminal_since_wall: Optional[float] = None
        self.coordinated_pause_complete = False
        self.coordinated_resume_active = False
        self.coordinated_resume_order: List[str] = []
        self.coordinated_resume_index = 0
        self.coordinated_resume_robot = ''
        self.coordinated_resume_dispatch_wall: Optional[float] = None
        self.coordinated_resume_ready_since_wall: Optional[float] = None
        self.coordinated_resume_start_pose: Dict[str, Pose] = {}
        self.coordinated_resume_pending_last_log_wall = 0.0
        self.follower_update_guard_until: Dict[str, float] = {}
        # Atomic cohort pause/resume state. These fields are F2-only and never
        # modify the shared V9 router, command gate, MotionLock, or Route Manager.
        self.atomic_pause_cohort: List[str] = []
        self.atomic_pause_targets: Dict[str, PoseStamped] = {}
        self.atomic_pause_poses: Dict[str, Pose] = {}
        self.atomic_pause_dispatched = False
        self.atomic_pause_complete = False
        self.atomic_resume_active = False
        self.atomic_resume_dispatched = False
        self.atomic_resume_cohort: List[str] = []
        self.atomic_resume_tickets: Dict[str, GoalTicket] = {}
        self.atomic_resume_targets: Dict[str, PoseStamped] = {}
        self.atomic_resume_synthetic_reached: Set[str] = set()
        self.atomic_resume_ready_since_wall: Optional[float] = None
        self.atomic_resume_pending_last_log_wall = 0.0
        self.atomic_resume_gate_token = ''
        self.atomic_resume_gate_required: Set[str] = set()
        self.atomic_resume_gate_prepare_started_wall: Optional[float] = None
        self.atomic_resume_gate_ready_started_wall: Optional[float] = None
        self.atomic_resume_gate_release_started_wall: Optional[float] = None
        self.atomic_resume_gate_release_dispatched = False
        # V6 sequential operator-style resume state. These fields are
        # coordinator bookkeeping only; no Fleet gate token is sent and no new
        # complete front action is created.
        self.atomic_resume_required_order: List[str] = []
        self.atomic_resume_dispatch_index = 0
        self.atomic_resume_current_robot = ''
        self.atomic_resume_current_dispatch_wall: Optional[float] = None
        self.atomic_resume_current_stable_since_wall: Optional[float] = None
        # V6.4: recovery uses the existing bounded physical-recovery allowance
        # instead of consuming the ordinary 15-second resume confirmation timer.
        self.atomic_resume_current_recovery_hold_started_wall: Optional[float] = None
        self.atomic_resume_current_recovery_hold_reason = ''
        self.atomic_resume_dispatched_robots: Set[str] = set()

        # STAGE2H_P1_EARLY_FOLLOWER_REARM
        #
        # During a user Fleet resume the selected leader's preserved router
        # front action is restarted first.  As soon as that leader is again
        # NAVIGATING and physically STABLE, the V7.1 logical followers may
        # re-enter FORMATION together while the existing 2.5 s leader safety
        # confirmation continues independently.
        #
        # False means the atomic resume barrier must still hold V7.1 followers.
        self.atomic_resume_followers_released = False

        self.atomic_phase_lock_active = False
        self.last_targets: Dict[str, PoseStamped] = {}
        self.last_target_sent_wall: Dict[str, float] = {
            robot_id: 0.0 for robot_id in self.robot_ids
        }
        self.previous_predecessor_xy: Dict[str, Tuple[float, float]] = {}
        self.initial_poses: Dict[str, Pose] = {}
        self.released_followers: Set[str] = set()
        # V6.5 coupled formation state. The leader trajectory is stored as
        # cumulative arc length + map-frame pose, allowing both followers to
        # target lagged points on one common travelled path instead of chasing
        # each predecessor's delayed current pose.
        self.coupled_mode_active = False
        self.coupled_initial_heading = 0.0
        self.coupled_initial_offsets: Dict[str, Tuple[float, float]] = {}
        self.coupled_leader_trajectory: List[Tuple[float, Pose]] = []
        self.coupled_trajectory_length_m = 0.0
        self.coupled_acquisition_progress = 0.0
        # V6.11 authoritative leader trail. Every follower references this same
        # cumulative arc-length path, eliminating predecessor-to-predecessor error
        # accumulation and moving-target offset chasing.
        self.trail_v6_11: List[Tuple[float, Pose]] = []
        self.trail_length_m_v6_11 = 0.0
        self.trail_target_s_v6_11: Dict[str, float] = {}
        self.trail_target_sequence_v6_11: Dict[str, int] = {
            robot_id: 0 for robot_id in self.robot_ids
        }
        self.trail_entry_spin_done_v6_11: Set[str] = set()
        self.trail_corner_spin_done_v6_11: Dict[str, Set[int]] = {
            robot_id: set() for robot_id in self.robot_ids
        }
        self.trail_last_velocity_log_wall_v6_11 = 0.0
        self.trail_final_targets_v6_11: Dict[str, PoseStamped] = {}
        self.trail_latest_plan_v6_11: Dict[str, List[Pose]] = {
            robot_id: [] for robot_id in self.robot_ids
        }
        self.trail_latest_plan_wall_v6_11: Dict[str, float] = {
            robot_id: 0.0 for robot_id in self.robot_ids
        }
        self.trail_plan_spin_done_v6_11: Dict[str, Set[Tuple[int, int]]] = {
            robot_id: set() for robot_id in self.robot_ids
        }
        # V6.12 runtime master-path state. Arc coordinates start at the
        # deterministic back-extension tail. leader_start_s identifies the
        # planner path's original start point inside that common geometry.
        self.shared_master_path_v6_12: Optional[NavPath] = None
        self.shared_master_arc_v6_12: List[Tuple[float, PoseStamped]] = []
        self.shared_master_length_v6_12 = 0.0
        self.shared_leader_start_s_v6_12 = 0.0
        self.shared_final_s_v6_12: Dict[str, float] = {}
        self.shared_command_end_s_v6_12: Dict[str, float] = {}
        self.shared_corner_events_v6_12: List[Tuple[float, float, float, int]] = []
        self.shared_corner_done_v6_12: Dict[str, Set[int]] = {
            robot_id: set() for robot_id in self.robot_ids
        }
        self.shared_path_retry_count_by_robot_v6_12: Dict[str, int] = {
            robot_id: 0 for robot_id in self.robot_ids
        }
        self.shared_last_speed_log_wall_v6_12 = 0.0
        self.shared_last_speed_update_wall_v6_12: Dict[str, float] = {
            robot_id: time.monotonic() for robot_id in self.robot_ids
        }
        self.predictive_acquisition_hold_robots_v6_12_2: Set[str] = set()
        self.predictive_acquisition_hold_reason_v6_12_2 = ''
        self.predictive_merge_last_log_wall_v6_12_2 = 0.0
        self.coupled_last_speed_percent: Dict[str, float] = {
            robot_id: 100.0 for robot_id in self.robot_ids
        }
        self.coupled_last_speed_log_wall = 0.0
        self.sequential_last_speed_update_wall: Dict[str, float] = {
            robot_id: 0.0 for robot_id in self.robot_ids
        }
        self.sequential_last_speed_log_wall = 0.0
        self.formation_v6_9_last_geometry_log_wall = 0.0
        self.formation_v6_9_last_mode = 'IDLE'
        self.paused_by_f2: Set[str] = set()
        self.hold_reason = ''
        self.hold_clear_since_wall: Optional[float] = None
        self.retry_hold_active = False
        self.retry_hold_reason = ''
        self.retry_hold_robot = ''
        self.leader_retry_attempt = 0
        self.leader_pose_acceptance_used = False
        self.leader_position_error_m: Optional[float] = None
        self.leader_yaw_error_rad: Optional[float] = None
        self.follower_retry_attempts: Dict[str, int] = {
            robot_id: 0 for robot_id in self.robot_ids
        }
        self.finalization_hold_active = False
        self.finalization_active_robot = ''
        self.finalization_hold_reason = ''
        self.finalization_stage = ''
        self.finalization_continuation_robots: Set[str] = set()
        self.finalization_handoff_heading: Optional[float] = None
        self.finalization_handoff_release_distance = 0.0
        self.finalization_handoff_ready = False
        self.finalization_handoff_last_log_wall = 0.0
        self.strict_finalization_stage_active = False
        self.pre_slot_targets: Dict[str, PoseStamped] = {}
        self.formation_anchor_pose: Optional[Pose] = None
        self.formation_anchor_position_shift_m: Optional[float] = None
        self.formation_anchor_yaw_shift_rad: Optional[float] = None

        status_hz = max(
            0.5, float(self.get_parameter('status_publish_hz').value)
        )
        self.status_timer = self.create_timer(
            1.0 / status_hz,
            self._publish_status,
            callback_group=self.callback_group,
        )

        self.get_logger().info('===============================================')
        self.get_logger().info('Omokai Fleet F2 Column Formation started')
        self.get_logger().info(f'Robots: {self.robot_ids}')
        self.get_logger().info(f'Router action: {self.router_action_name}')
        self.get_logger().info('Motion path: F2 -> existing router -> Nav2 -> safety stack')
        self.get_logger().info('Direct wheel command publishers: NONE')
        self.get_logger().info(
            'Fleet pause/resume ownership: exact router operator preserved-front-action '
            'lifecycle; Fleet publishes pause/resume requests while the router keeps '
            'the complete front action alive and restarts only its Nav2 backend'
        )
        self.get_logger().info(
            'Fleet coordination: ATOMIC ACTIVE-FRONT operator pause plus SEQUENTIAL '
            'operator resume with PASSIVE-HOLD EXCLUSION. No complete front-action '
            'cancellation/recreation, no Fleet PREPARE/RELEASE token and no custom '
            'Fleet ramp are used. Robots already stopped by an F2 retry, finalization '
            'or safety hold remain held and cannot block the active resume cohort.'
        )
        self.get_logger().info(
            'Leader abort recovery: up to '
            f'{self.leader_abort_retry_count} guarded retries'
        )
        self.get_logger().info(
            'Leader completion guard: pose-accept after '
            f'{self.leader_pose_accept_stable_sec:.1f}s within '
            f'{self.leader_pose_accept_position_m:.2f}m / '
            f'{self.leader_pose_accept_yaw_rad:.2f}rad'
        )
        self.get_logger().info(
            'Leader progress watchdog: guarded retry after '
            f'{self.leader_no_progress_timeout_sec:.1f}s without material progress'
        )
        self.get_logger().info(
            'Follower load shaping (legacy progressive fallback): '
            f'>={self.follower_update_min_interval_sec:.1f}s, '
            f'>={self.follower_update_distance_m:.2f}m, '
            f'max {self.follower_updates_per_cycle} update(s)/cycle'
        )
        self.get_logger().info(
            'F2 coupled column [F2_COUPLED_COLUMN_V6_5]: '
            f'enabled={self.coupled_column_enabled}; rolling acquisition='
            f'{self.coupled_acquisition_distance_m:.2f}m; initial_preview='
            f'{self.coupled_initial_preview_m:.2f}m; common leader-trajectory '
            f'lag targets; update>={self.coupled_update_min_interval_sec:.2f}s/'
            f'{self.coupled_update_distance_m:.2f}m/'
            f'{self.coupled_update_yaw_rad:.2f}rad; max '
            f'{self.coupled_updates_per_cycle} follower updates/cycle; '
            f'spacing_governor={self.coupled_spacing_governor_enabled}. '
            'Governor uses Nav2 SpeedLimit only; direct wheel publishers remain NONE.'
        )
        self.get_logger().info(
            'F2 sequential adaptive spacing [F2_SEQUENTIAL_ADAPTIVE_SPACING_V6_6]: '
            f'coupled_enabled={self.coupled_column_enabled}; '
            'ordered follower release retained; '
            f'release=max({self.sequential_min_release_distance_m_v6_6:.2f}m, '
            f'{self.sequential_release_fraction_v6_6:.2f}*spacing); '
            f'speed_governor={self.sequential_spacing_governor_enabled}; '
            f'deadband={self.sequential_spacing_deadband_m:.2f}m; '
            f'min_speed={self.sequential_min_speed_percent:.0f}%; '
            f'slew={self.sequential_speed_slew_percent_per_sec:.0f}%/s; '
            'follower goal-update load shaping remains conservative.'
        )
        if self.configured_minimum_spacing_m > self.minimum_spacing_m + 1e-9:
            self.get_logger().warn(
                'F2 V6.7.1 SPACING COMPATIBILITY OVERRIDE | '
                f'configured_minimum={self.configured_minimum_spacing_m:.2f}m | '
                f'effective_minimum={self.minimum_spacing_m:.2f}m | '
                'legacy launch/YAML minimum is higher than the V6.7 tight-spacing contract'
            )
        self.get_logger().info(
            'F2 spacing contract [F2_TIGHT_SEQUENTIAL_ALIGNMENT_V6_7_1]: '
            f'default={self.default_spacing_m:.2f}m | '
            f'configured_min={self.configured_minimum_spacing_m:.2f}m | '
            f'effective_min={self.minimum_spacing_m:.2f}m | '
            f'max={self.maximum_spacing_m:.2f}m'
        )

        self.get_logger().info(
            'F2 tight sequential alignment [F2_TIGHT_SEQUENTIAL_ALIGNMENT_V6_7]: '
            f'spacing={self.default_spacing_m:.2f}m; '
            f'leader_accept={self.leader_pose_accept_position_m:.2f}m; '
            f'follower_updates>={self.follower_update_min_interval_sec:.1f}s/'
            f'{self.follower_update_distance_m:.2f}m/'
            f'{self.follower_update_yaw_rad:.2f}rad; '
            f'heading_align={self.pre_slot_heading_alignment_enabled}; '
            f'strict_finalization={self.strict_finalization_after_handoff_v6_7}; '
            f'handoff_timeout={self.finalization_handoff_timeout_sec:.1f}s.'
        )
        self.get_logger().info(
            'F2 tight catch-up [F2_TIGHT_CATCHUP_V6_8]: '
            f'desired_spacing={self.default_spacing_m:.2f}m; '
            f'release=max({self.sequential_min_release_distance_m_v6_6:.2f}m, '
            f'{self.sequential_release_fraction_v6_6:.2f}*spacing); '
            f'gap_band=+/-{self.sequential_spacing_deadband_m:.2f}m; '
            f'hard_gap_error={self.sequential_spacing_hard_error_m:.2f}m; '
            f'catchup_floor={self.sequential_min_speed_percent:.0f}%; '
            f'slew={self.sequential_speed_slew_percent_per_sec:.0f}%/s; '
            f'follower_refresh>={self.follower_update_min_interval_sec:.1f}s/'
            f'{self.follower_update_distance_m:.2f}m/'
            f'{self.follower_update_yaw_rad:.2f}rad; coupled=False.'
        )
        self.get_logger().info(
            'F2 three-robot velocity governor '
            '[F2_THREE_ROBOT_VELOCITY_GOVERNOR_V6_9]: '
            f'enabled={self.formation_velocity_governor_v6_9_enabled}; '
            'speed_coordination=ALWAYS_ACTIVE_AFTER_RELEASE; '
            f'strict_deadband=+/-{self.formation_strict_deadband_m_v6_9:.2f}m; '
            f'relaxed_deadband=+/-{self.formation_relaxed_deadband_m_v6_9:.2f}m; '
            f'lateral_relax={self.formation_lateral_relax_start_m_v6_9:.2f}->'
            f'{self.formation_lateral_relax_full_m_v6_9:.2f}m; '
            f'heading_relax={self.formation_heading_relax_start_rad_v6_9:.2f}->'
            f'{self.formation_heading_relax_full_rad_v6_9:.2f}rad; '
            f'max_relative_delta={self.formation_max_relative_speed_delta_percent_v6_9:.0f}%; '
            'tight geometry relaxes spacing strictness but never disables speed coordination.'
        )
        self.get_logger().info(
            'F2 compact pre-spin/exact-final [F2_COMPACT_PRESPIN_EXACT_FINAL_V6_10]: '
            f'relaxed_target_extra={self.formation_relaxed_target_extra_m_v6_10:.2f}m; '
            f'severe_gap={self.formation_severe_gap_error_m_v6_10:.2f}m; '
            f'severe_floor={self.formation_severe_catchup_floor_percent_v6_10:.0f}%; '
            f'pre_spin={self.pre_spin_enabled_v6_10}; '
            f'sharp={self.pre_spin_sharp_turn_rad_v6_10:.2f}rad; '
            f'behind={self.pre_spin_behind_turn_rad_v6_10:.2f}rad; '
            f'close={self.pre_spin_close_distance_m_v6_10:.2f}m/'
            f'{self.pre_spin_close_turn_rad_v6_10:.2f}rad; '
            f'active_target_hold={self.follower_active_target_hold_distance_m_v6_10:.2f}m; '
            f'final_exact_corrections={self.final_slot_exact_corrections_v6_10}; '
            f'router_success_grace={self.terminal_router_success_grace_sec_v6_10:.2f}s.'
        )
        self.get_logger().info(
            'F2 leader-trail convoy [F2_TRAIL_CONVOY_PATH_SPIN_V6_11]: '
            f'enabled={self.trail_convoy_enabled_v6_11}; '
            f'sample={self.trail_sample_distance_m_v6_11:.2f}m; '
            f'release={self.trail_release_distance_m_v6_11:.2f}m; '
            f'lookahead={self.trail_target_lookahead_m_v6_11:.2f}m; '
            f'max_segment={self.trail_max_segment_m_v6_11:.2f}m; '
            'followers use stable breadcrumbs on ONE leader-travelled trail; '
            'speed coordination uses trail arc-length progress; automatic V6.10 '
            'target-behind PRE_SPIN is disabled in trail mode.'
        )
        self.get_logger().info(
            'F2 V6.11 path-event spin: '
            f'entry_behind>={self.trail_entry_behind_turn_rad_v6_11:.2f}rad; '
            f'sharp_corner>={self.trail_sharp_turn_rad_v6_11:.2f}rad; '
            f'corner_arrival={self.trail_turn_arrival_m_v6_11:.2f}m; '
            f'leader_plan_topics={self.trail_plan_topics_v6_11}; '
            f'plan_lookahead={self.trail_plan_spin_lookahead_m_v6_11:.2f}m; '
            'Spin occurs only for an actual goal directly behind the robot or for '
            'a genuinely sharp Nav2/master-trail corner, never merely because a '
            'moving follower target happens to lie behind the robot.'
        )
        self.get_logger().info(
            'F2 V6.11 trail final slots: '
            f'position<={self.trail_final_position_accept_m_v6_11:.2f}m; '
            f'yaw<={self.trail_final_yaw_accept_rad_v6_11:.2f}rad; '
            'Robot 2 final=S_goal-spacing and Robot 3 final=S_goal-2*spacing on '
            'the same leader trail.'
        )
        self.get_logger().warning(
            'F2 TRUE SHARED MASTER PATH [F2_TRUE_SHARED_MASTER_PATH_V6_12]: '
            f'enabled={self.shared_master_path_v6_12_enabled}; one ComputePathToPose '
            'generation is frozen before cruise; V6.12.2 followers use predictive rolling intercepts, then all three '
            'robots execute FollowPath suffixes of that SAME geometry. '
            f'spacing={self.default_spacing_m:.2f}m; deadband=+/-'
            f'{self.shared_spacing_deadband_m_v6_12:.2f}m; severe='
            f'{self.shared_spacing_severe_error_m_v6_12:.2f}m; hard='
            f'{self.shared_spacing_hard_error_m_v6_12:.2f}m.'
        )
        self.get_logger().info(
            'F2 V6.12 path-event Spin: NO generic pre-spin; '
            f'entry-behind>={self.shared_entry_behind_turn_rad_v6_12:.2f}rad OR '
            f'master-corner>={self.shared_corner_turn_rad_v6_12:.2f}rad only.'
        )
        self.get_logger().warning(
            'F2 V6.12.2 PREDICTIVE SMOOTH MERGE HOLD READY | '
            f'enabled={self.predictive_merge_v6_12_2_enabled} | '
            f'release_extra={self.predictive_release_extra_m_v6_12_2:.2f}m | '
            f'min_rolling={self.predictive_min_rolling_percent_v6_12_2:.0f}% | '
            f'upstream_slew={self.predictive_upstream_slew_percent_per_sec_v6_12_2:.1f}%/s | '
            'P0_REQUIRED=FALSE | true_hold=LAST_RESORT_PRESERVED_FOLLOW_PATH'
        )

        self.get_logger().warning(
            'F2 V7.1 ISOLATED CONTINUOUS FORMATION READY | '
            f'enabled={self.continuous_formation_v7_1_enabled} | '
            f'default_shape={self.continuous_formation_default_shape_v7_1} | '
            f'control={1.0 / self.continuous_formation_control_period_v7_1:.1f}Hz | '
            'R1_NAV2=UNCHANGED | R2_R3_NAV2_YAML=UNCHANGED | '
            'followers=STANDALONE_CONTROLLER+COMMAND_STATUS_MUX | spacing=0.50m'
        )

        self.get_logger().info(
            'F2 terminal router drain [F2_TERMINAL_ROUTER_DRAIN_V6_6]: '
            f'timeout={self.terminal_router_drain_timeout_sec:.1f}s; '
            'leftover PAUSED/RESUME_WAIT/recovery front actions are canceled and '
            'verified terminal before Fleet success is published.'
        )
        self.get_logger().info(
            'Follower finalization: adaptive entry -> straight final-slot; '
            f'up to {self.follower_finalization_retry_count} guarded retries'
        )
        self.get_logger().info(
            'F2 finalization handoff [F2_FINALIZATION_HANDOFF_V6_2]: '
            f'enabled={self.finalization_handoff_enabled}, '
            f'timeout={self.finalization_handoff_timeout_sec:.1f}s, '
            f'stable={self.finalization_handoff_stable_sec:.1f}s, '
            f'min_clearance_fraction='
            f'{self.finalization_handoff_min_clearance_fraction:.2f}, '
            f'min_longitudinal='
            f'{self.finalization_handoff_min_longitudinal_m:.2f}m, '
            f'max_lateral={self.finalization_handoff_max_lateral_m:.2f}m. '
            'Safe downstream followers keep their existing front actions; '
            'unsafe geometry falls back to sequential hold.'
        )
        self.get_logger().info(
            'F2 finalization resume barrier [F2_FINALIZATION_RESUME_BARRIER_V6_3]: '
            'enabled=True; finalization stage replacement waits for the complete '
            'preserved-front resume transaction; authoritative newer pre-slot/final-slot '
            'generations are treated as superseded rather than failed.'
        )
        self.get_logger().info(
            'F2 recovery-aware preserved-front resume '
            '[F2_RECOVERY_AWARE_RESUME_V6_4]: enabled=True; '
            'RESUME_WAIT/RESUMING/RECOVERING/PHYSICAL_RECOVERY_HOLD/SYNC_WAIT '
            'and recoverable escape-hold states are temporary continuation holds; '
            f'max_hold={self.physical_recovery_continuation_timeout_sec:.1f}s; '
            'terminal localization/stuck/cancel and physical-instability states '
            'still fail closed.'
        )
        self.get_logger().info(
            'Follower watchdog: recompute adaptive entry after '
            f'{self.follower_no_progress_timeout_sec:.1f}s without material progress'
        )
        self.get_logger().info(
            'Physical-recovery continuity: '
            f'enabled={self.physical_recovery_continuation_enabled}; '
            'leader/follower watchdog clocks freeze while router recovery owns '
            f'the robot; max hold={self.physical_recovery_continuation_timeout_sec:.1f}s; '
            f'resume confirmation={self.physical_recovery_resume_confirmation_sec:.1f}s'
        )
        self.get_logger().info(
            'Final pose acceptance: '
            f'<={self.follower_pose_accept_position_m:.2f}m, '
            f'<={self.follower_pose_accept_yaw_rad:.2f}rad'
        )
        self.get_logger().info(
            'Internal F2 cancellation: direct action-goal cancellation; '
            'RViz/user hard-stop topic is not used for retries'
        )
        self.get_logger().info(
            'Final column anchor: settled live leader pose prevents compounded '
            'Robot 3 slot error after leader pose acceptance'
        )
        self.get_logger().info(
            'Coordinator executor threads: 3 (reduced from 6)'
        )
        self.get_logger().info('===============================================')
        self._publish_status()

    def _string_list(self, name: str) -> List[str]:
        return [
            str(value).strip()
            for value in self.get_parameter(name).value
            if str(value).strip()
        ]

    @staticmethod
    def _copy_pose(pose: Pose) -> Pose:
        return copy.deepcopy(pose)

    @staticmethod
    def _copy_pose_stamped(pose: PoseStamped) -> PoseStamped:
        return copy.deepcopy(pose)

    @staticmethod
    def _yaw_from_quaternion(q: Quaternion) -> float:
        siny_cosp = 2.0 * (float(q.w) * float(q.z) + float(q.x) * float(q.y))
        cosy_cosp = 1.0 - 2.0 * (
            float(q.y) * float(q.y) + float(q.z) * float(q.z)
        )
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _quaternion_from_yaw(yaw: float) -> Quaternion:
        q = Quaternion()
        q.z = math.sin(0.5 * yaw)
        q.w = math.cos(0.5 * yaw)
        return q

    @staticmethod
    def _normalize_quaternion(q: Quaternion) -> Quaternion:
        norm = math.sqrt(
            float(q.x) ** 2
            + float(q.y) ** 2
            + float(q.z) ** 2
            + float(q.w) ** 2
        )
        if norm < 1e-9:
            return ColumnFormationCoordinator._quaternion_from_yaw(0.0)
        result = Quaternion()
        result.x = float(q.x) / norm
        result.y = float(q.y) / norm
        result.z = float(q.z) / norm
        result.w = float(q.w) / norm
        return result

    @staticmethod
    def _angle_difference(a: float, b: float) -> float:
        return math.atan2(math.sin(a - b), math.cos(a - b))

    @staticmethod
    def _distance(a: Pose, b: Pose) -> float:
        return math.hypot(
            float(a.position.x) - float(b.position.x),
            float(a.position.y) - float(b.position.y),
        )

    def _physical_ready_cb(self, robot_id: str, msg: Bool) -> None:
        with self.lock:
            if robot_id in self.physical_ready:
                self.physical_ready[robot_id] = bool(msg.data)

    def _physical_state_cb(self, robot_id: str, msg: String) -> None:
        with self.lock:
            if robot_id in self.physical_state:
                self.physical_state[robot_id] = (
                    str(msg.data).strip().upper() or 'UNKNOWN'
                )

    def _fleet_resume_gate_state_cb(
        self,
        robot_id: str,
        msg: String,
    ) -> None:
        parts = str(msg.data).split('|', 2)
        phase = parts[0].strip().upper() if parts else 'UNKNOWN'
        token = parts[1].strip() if len(parts) >= 2 else ''
        detail = parts[2].strip() if len(parts) >= 3 else ''
        with self.lock:
            if robot_id in self.fleet_resume_gate_phase:
                self.fleet_resume_gate_phase[robot_id] = phase or 'UNKNOWN'
                self.fleet_resume_gate_token[robot_id] = token
                self.fleet_resume_gate_detail[robot_id] = detail

    def _publish_fleet_resume_gate_command(
        self,
        robot_id: str,
        action: str,
        token: str,
    ) -> None:
        publisher = self.fleet_resume_command_publishers.get(robot_id)
        if publisher is None:
            return
        publisher.publish(
            String(data=f'{str(action).strip().upper()}|{str(token).strip()}')
        )

    def _fleet_resume_gate_status(
        self,
        robot_id: str,
    ) -> Tuple[str, str, str]:
        with self.lock:
            return (
                self.fleet_resume_gate_phase.get(robot_id, 'UNKNOWN'),
                self.fleet_resume_gate_token.get(robot_id, ''),
                self.fleet_resume_gate_detail.get(robot_id, ''),
            )

    def _fleet_resume_gate_matches(
        self,
        robot_id: str,
        token: str,
        allowed_phases: Set[str],
    ) -> bool:
        phase, observed_token, _ = self._fleet_resume_gate_status(robot_id)
        return observed_token == token and phase in allowed_phases

    def _reset_coordinated_pause_resume_state_locked(self) -> None:
        self.coordinated_pause_order = []
        self.coordinated_pause_index = 0
        self.coordinated_pause_terminal_since_wall = None
        self.coordinated_pause_complete = False
        self.coordinated_resume_active = False
        self.coordinated_resume_order = []
        self.coordinated_resume_index = 0
        self.coordinated_resume_robot = ''
        self.coordinated_resume_dispatch_wall = None
        self.coordinated_resume_ready_since_wall = None
        self.coordinated_resume_start_pose.clear()
        self.coordinated_resume_pending_last_log_wall = 0.0
        self.follower_update_guard_until.clear()
        self.atomic_pause_cohort = []
        self.atomic_pause_targets.clear()
        self.atomic_pause_poses.clear()
        self.atomic_pause_dispatched = False
        self.atomic_pause_complete = False
        self.atomic_resume_active = False
        self.atomic_resume_dispatched = False
        self.atomic_resume_cohort = []
        self.atomic_resume_tickets.clear()
        self.atomic_resume_targets.clear()
        self.atomic_resume_synthetic_reached.clear()
        self.atomic_resume_ready_since_wall = None
        self.atomic_resume_pending_last_log_wall = 0.0
        self.atomic_resume_gate_token = ''
        self.atomic_resume_gate_required.clear()
        self.atomic_resume_gate_prepare_started_wall = None
        self.atomic_resume_gate_ready_started_wall = None
        self.atomic_resume_gate_release_started_wall = None
        self.atomic_resume_gate_release_dispatched = False
        self.atomic_resume_required_order = []
        self.atomic_resume_dispatch_index = 0
        self.atomic_resume_current_robot = ''
        self.atomic_resume_current_dispatch_wall = None
        self.atomic_resume_current_stable_since_wall = None
        self.atomic_resume_current_recovery_hold_started_wall = None
        self.atomic_resume_current_recovery_hold_reason = ''
        self.atomic_resume_dispatched_robots.clear()
        self.atomic_resume_followers_released = False
        self.fleet_operator_pause_cohort = []
        self.fleet_operator_passive_holds.clear()
        self.fleet_operator_pause_tickets.clear()
        self.fleet_operator_pause_requested.clear()
        self.fleet_operator_paused_robots.clear()
        self.fleet_operator_pause_started_wall = None
        self.fleet_operator_pause_failures.clear()
        self.fleet_operator_resumed_robots.clear()
        self.atomic_phase_lock_active = False

    def _ordered_pause_candidates(
        self, candidates: Set[str]
    ) -> List[str]:
        with self.lock:
            mission_order = list(self.ordered_robots)
        ordered = [
            robot_id for robot_id in reversed(mission_order)
            if robot_id in candidates
        ]
        ordered.extend(
            robot_id for robot_id in sorted(candidates, reverse=True)
            if robot_id not in ordered
        )
        return ordered

    def _ordered_resume_candidates(
        self, candidates: Set[str]
    ) -> List[str]:
        with self.lock:
            mission_order = list(self.ordered_robots)
        ordered = [
            robot_id for robot_id in mission_order
            if robot_id in candidates
        ]
        ordered.extend(
            robot_id for robot_id in sorted(candidates)
            if robot_id not in ordered
        )
        return ordered

    def _dynamic_resume_target(
        self,
        robot_id: str,
        ticket: GoalTicket,
    ) -> Tuple[PoseStamped, str]:
        """Refresh only moving follower targets; preserve all fixed stages."""
        label = str(ticket.label)
        if not (label.startswith('follow_') or label.startswith('depart_follow_')):
            return self._copy_pose_stamped(ticket.target), 'preserved_stage_target'

        with self.lock:
            order = list(self.ordered_robots)
            spacing = float(self.spacing_m)
        try:
            index = order.index(robot_id)
        except ValueError:
            return self._copy_pose_stamped(ticket.target), 'preserved_stage_target'
        if index <= 0:
            return self._copy_pose_stamped(ticket.target), 'preserved_stage_target'

        predecessor_id = order[index - 1]
        predecessor = self._robot_pose(predecessor_id)
        if predecessor is None:
            return self._copy_pose_stamped(ticket.target), 'preserved_stage_target'
        heading = self._predecessor_heading(robot_id, predecessor)
        target = self._stamped(
            self._slot_from_pose(predecessor, heading, spacing)
        )
        return target, f'fresh_slot_behind_{predecessor_id}'

    def _resume_robot_is_ready(self, robot_id: str) -> Tuple[bool, str]:
        with self.lock:
            view = self.robots.get(robot_id)
            physical_ready = bool(self.physical_ready.get(robot_id, False))
            physical_state = self.physical_state.get(robot_id, 'UNKNOWN')
            if view is None:
                return False, 'fleet view missing'
            token = self._navigation_state_token(view.navigation_state)
            if not view.pose_ready:
                return False, 'pose not ready'
            if not view.localization_ready:
                return False, 'localization not ready'
            if not physical_ready:
                return False, 'physical_stability_ready=false'
            if physical_state != 'STABLE':
                return False, f'physical_state={physical_state}'
            if token in self.unsafe_navigation_states:
                return False, f'navigation_state={token}'
        return True, ''

    def _atomic_snapshot_targets(
        self,
        tickets: Dict[str, GoalTicket],
    ) -> Tuple[Dict[str, Pose], Dict[str, PoseStamped]]:
        """Build one coherent stopped-formation pose/target snapshot."""
        with self.lock:
            order = list(self.ordered_robots)
            spacing = float(self.spacing_m)
            pose_snapshot = {
                robot_id: self._copy_pose(view.pose)
                for robot_id, view in self.robots.items()
                if view.pose_ready and view.localization_ready
            }

        targets: Dict[str, PoseStamped] = {}
        for robot_id, ticket in tickets.items():
            label = str(ticket.label)
            target = self._copy_pose_stamped(ticket.target)
            if label.startswith('follow_') or label.startswith('depart_follow_'):
                try:
                    index = order.index(robot_id)
                except ValueError:
                    index = -1
                if index > 0:
                    predecessor_id = order[index - 1]
                    predecessor = pose_snapshot.get(predecessor_id)
                    if predecessor is not None:
                        heading = self._yaw_from_quaternion(
                            predecessor.orientation
                        )
                        target = self._stamped(
                            self._slot_from_pose(predecessor, heading, spacing)
                        )
            targets[robot_id] = target
        return pose_snapshot, targets

    def _atomic_resume_pose_accepted(
        self,
        robot_id: str,
        ticket: GoalTicket,
        target: PoseStamped,
        pose_snapshot: Dict[str, Pose],
    ) -> Tuple[bool, float, float]:
        actual = pose_snapshot.get(robot_id)
        if actual is None:
            return False, math.inf, math.inf
        position_error, yaw_error = self._pose_errors(actual, target.pose)
        # Resume-only micro-goal suppression. A stopped robot already close to
        # its coherent cohort target must not receive a short aggressive Nav2
        # correction merely to perfect yaw. Final formation anchoring uses the
        # settled physical pose, so accepting this pose preserves coherence.
        accepted = (
            position_error <= self.atomic_resume_near_goal_position_m
            and yaw_error <= self.atomic_resume_near_goal_yaw_rad
        )
        return accepted, position_error, yaw_error

    def _complete_paused_ticket_by_pose_acceptance(
        self,
        ticket: GoalTicket,
        target: PoseStamped,
    ) -> None:
        """Complete a paused micro-goal without restarting Nav2."""
        robot_id = ticket.robot_id
        now = time.monotonic()
        with self.lock:
            self.goal_generation[robot_id] += 1
            ticket.generation = self.goal_generation[robot_id]
            ticket.target = self._copy_pose_stamped(target)
            ticket.accepted_event = threading.Event()
            ticket.result_event = threading.Event()
            ticket.accepted_event.set()
            ticket.result_event.set()
            ticket.accepted = True
            ticket.status = GoalStatus.STATUS_SUCCEEDED
            ticket.error = ''
            ticket.local_timeout_reason = ''
            ticket.goal_handle = None
            ticket.cancel_future = None
            ticket.internal_cancel_requested = False
            ticket.internal_cancel_reason = ''
            ticket.fleet_pause_requested = False
            ticket.fleet_pause_terminal = False
            ticket.fleet_pause_started_wall = None
            ticket.fleet_resume_count += 1
            self.current_tickets[robot_id] = ticket
            self.route_style_paused_tickets.pop(robot_id, None)
            self.route_style_pause_failures.pop(robot_id, None)
            self.active_goal_robots.discard(robot_id)
            self.last_targets[robot_id] = self._copy_pose_stamped(target)
            self.last_target_sent_wall[robot_id] = now
        self.get_logger().warning(
            'F2 ATOMIC RESUME NEAR-GOAL SUPPRESSED | '
            f'robot={robot_id} | stage={ticket.label} | '
            'pose accepted without restarting Nav2'
        )
        self._publish_targets()

    def _atomic_pause_resume_locked(self) -> bool:
        with self.lock:
            return bool(
                self.atomic_phase_lock_active
                or self.atomic_resume_active
                or self.fleet_front_pause_active
                or self.fleet_paused
                or self.fleet_mode == 'PAUSED'
            )

    def _wait_for_atomic_phase_unlock(self) -> bool:
        """Prevent mission-stage transitions during PAUSING/PAUSED/RESUMING."""
        last_log = 0.0
        while True:
            if self.cancel_event.is_set():
                return False
            if not self._atomic_pause_resume_locked():
                return True
            now = time.monotonic()
            if now - last_log >= 2.0:
                last_log = now
                self.get_logger().warning(
                    'F2 ATOMIC MISSION PHASE LOCK | '
                    'stage transition deferred until the complete pause/resume '
                    'cohort is active and stable'
                )
            self._synchronize_holds()
            time.sleep(self.control_period)

    def _wait_for_finalization_resume_barrier(
        self,
        robot_id: str,
        transition: str,
    ) -> bool:
        """Do not replace a finalization front action during cohort resume."""
        if not self._atomic_pause_resume_locked():
            return True
        self.get_logger().warning(
            'F2 FINALIZATION RESUME BARRIER WAIT | '
            f'robot={robot_id} | transition={transition} | '
            'the next F2 stage goal is deferred until the complete preserved-front '
            'resume cohort is confirmed.'
        )
        if not self._wait_for_atomic_phase_unlock():
            return False
        self.get_logger().warning(
            'F2 FINALIZATION RESUME BARRIER RELEASED | '
            f'robot={robot_id} | transition={transition} | '
            'the preserved-front resume transaction is complete; stage replacement '
            'may proceed.'
        )
        return True

    @staticmethod
    def _is_finalization_stage_label(label: str) -> bool:
        token = str(label).strip().lower()
        return token.startswith('pre_slot_') or token.startswith('final_slot_')

    def _resume_ticket_superseded_by_finalization(
        self,
        robot_id: str,
        ticket: GoalTicket,
    ) -> Tuple[bool, str]:
        """Recognize only an authoritative newer F2 finalization stage."""
        with self.lock:
            current = self.current_tickets.get(robot_id)
            current_generation = int(self.goal_generation.get(robot_id, 0))
            finalization_active = bool(self.finalization_hold_active)
            finalization_robot = str(self.finalization_active_robot)
            mission_active = bool(self.active and not self.mission_terminalized)

        if not mission_active or current is None or current is ticket:
            return False, ''
        if current.generation <= ticket.generation:
            return False, ''
        if current_generation != current.generation:
            return False, ''
        if not self._is_finalization_stage_label(current.label):
            return False, ''
        if not finalization_active or finalization_robot != robot_id:
            return False, ''
        return True, (
            f'old_generation={ticket.generation}, '
            f'new_generation={current.generation}, new_stage={current.label}'
        )

    def _advance_resume_after_finalization_supersession(
        self,
        robot_id: str,
        ticket: GoalTicket,
        now: float,
        detail: str,
    ) -> None:
        with self.lock:
            self.fleet_operator_paused_robots.discard(robot_id)
            self.fleet_operator_resumed_robots.add(robot_id)
            self.atomic_resume_synthetic_reached.add(robot_id)
            self.atomic_resume_dispatch_index += 1
            self.atomic_resume_current_robot = ''
            self.atomic_resume_current_dispatch_wall = None
            self.atomic_resume_current_stable_since_wall = None
            self.atomic_resume_current_recovery_hold_started_wall = None
            self.atomic_resume_current_recovery_hold_reason = ''
            self.atomic_resume_gate_prepare_started_wall = now
            next_index = self.atomic_resume_dispatch_index
        self.get_logger().warning(
            'F2 PRESERVED FRONT RESUME SUPERSEDED BY FINALIZATION | '
            f'robot={robot_id} | old_stage={ticket.label} | {detail} | '
            f'next_index={next_index} | mission_abort=FALSE'
        )

    def _fleet_state_cb(self, msg: FleetState) -> None:
        with self.lock:
            self.fleet_message_seen = True
            self.fleet_mode = str(msg.mode).strip().upper() or 'UNKNOWN'
            self.fleet_formation = str(msg.formation).strip().upper() or 'NONE'
            self.fleet_phase = str(msg.phase).strip() or 'UNKNOWN'
            self.fleet_mission_id = str(msg.mission_id).strip()
            self.fleet_paused = bool(msg.paused)
            self.all_agents_ready = bool(msg.all_agents_ready)

            for incoming in msg.agents:
                robot_id = str(incoming.robot_id).strip()
                if robot_id not in self.robots:
                    continue
                view = self.robots[robot_id]
                view.pose = self._copy_pose(incoming.pose)
                view.pose_ready = bool(incoming.pose_ready)
                view.localization_ready = bool(incoming.localization_ready)
                view.navigation_state = (
                    str(incoming.navigation_state).strip() or 'UNKNOWN'
                )
                view.route_active = bool(incoming.route_active)

            if (
                self.active
                and self.fleet_mode == 'FORMATION'
                and self.fleet_formation == 'COLUMN'
                and self.fleet_mission_id == self.mission_id
            ):
                self.ownership_confirmed = True

            if (
                self.active
                and self.ownership_confirmed
                and self.fleet_mode == 'IDLE'
                and self.fleet_phase == 'CANCELED'
            ):
                self.cancel_event.set()
                self.detail = 'Fleet ownership was canceled; stopping F2 goals'

    def _start_cb(
        self,
        request: StartColumn.Request,
        response: StartColumn.Response,
    ) -> StartColumn.Response:
        mission_id = str(request.mission_id).strip()
        leader = str(request.leader_robot).strip() or self.robot_ids[0]
        goal = self._copy_pose_stamped(request.leader_goal)
        spacing = float(request.spacing_m)
        if spacing <= 0.0:
            spacing = self.default_spacing_m

        with self.lock:
            if self.active or (self.worker is not None and self.worker.is_alive()):
                response.accepted = False
                response.phase = self.phase
                response.message = (
                    f'F2 already owns mission {self.mission_id!r} in phase {self.phase}'
                )
                return response
            if not mission_id:
                response.accepted = False
                response.phase = 'REJECTED'
                response.message = 'mission_id must not be empty'
                return response
            if leader not in self.robot_ids:
                response.accepted = False
                response.phase = 'REJECTED'
                response.message = (
                    f'leader_robot={leader!r} is invalid; configured={self.robot_ids}'
                )
                return response
            if self.continuous_formation_v7_1_enabled:
                # SELECTED-LEADER STAGE 2F-B3
                #
                # Preserve the proven three-robot V7.1 implementation, but allow
                # any configured robot to occupy the logical LEADER role.
                #
                # Runtime topology remains deterministic:
                #   order[0]  = selected leader
                #   order[1]  = logical F1
                #   order[2]  = logical F2
                #
                # The existing V7.1 execution path is already order-based.
                expected_v7_1 = ['robot_1', 'robot_2', 'robot_3']
                if self.robot_ids != expected_v7_1:
                    response.accepted = False
                    response.phase = 'REJECTED'
                    response.message = (
                        'V7.1 selected-leader isolated formation requires the proven '
                        f'three-robot fleet {expected_v7_1}; '
                        f'configured={self.robot_ids}, requested_leader={leader!r}'
                    )
                    return response
            if str(goal.header.frame_id).strip() != self.global_frame:
                response.accepted = False
                response.phase = 'REJECTED'
                response.message = (
                    f'leader_goal.header.frame_id must be {self.global_frame!r}'
                )
                return response
            goal_values = (
                float(goal.pose.position.x),
                float(goal.pose.position.y),
                float(goal.pose.position.z),
                float(goal.pose.orientation.x),
                float(goal.pose.orientation.y),
                float(goal.pose.orientation.z),
                float(goal.pose.orientation.w),
            )
            if not all(math.isfinite(value) for value in goal_values):
                response.accepted = False
                response.phase = 'REJECTED'
                response.message = 'leader_goal contains a non-finite value'
                return response
            if not (self.minimum_spacing_m <= spacing <= self.maximum_spacing_m):
                response.accepted = False
                response.phase = 'REJECTED'
                response.message = (
                    f'spacing_m={spacing:.3f} is outside '
                    f'[{self.minimum_spacing_m:.3f}, {self.maximum_spacing_m:.3f}]'
                )
                return response
            if not self.fleet_message_seen:
                response.accepted = False
                response.phase = 'REJECTED'
                response.message = 'No /omokai/fleet/state message has been received'
                return response
            if not self.all_agents_ready:
                response.accepted = False
                response.phase = 'REJECTED'
                response.message = 'All robots must have fresh poses and localization readiness'
                return response
            route_owners = [
                robot_id
                for robot_id, view in self.robots.items()
                if view.route_active
            ]
            if route_owners:
                response.accepted = False
                response.phase = 'REJECTED'
                response.message = (
                    f'Existing route ownership is active for {route_owners}; stop it first'
                )
                return response
            idle_navigation_states = {
                'IDLE', 'UNKNOWN', 'SUCCEEDED', 'REACHED', 'CANCELED', 'ABORTED'
            }
            reached_reuse = [
                robot_id
                for robot_id, view in self.robots.items()
                if self._navigation_state_token(view.navigation_state) == 'REACHED'
            ]
            if reached_reuse:
                self.get_logger().info(
                    'F2 REUSABLE TERMINAL NAVIGATION STATE | '
                    f'robots={reached_reuse} | state=REACHED | '
                    'completed goals are reusable for a new Fleet mission.'
                )
            busy_navigation = [
                robot_id
                for robot_id, view in self.robots.items()
                if self._navigation_state_token(view.navigation_state)
                not in idle_navigation_states
            ]
            if busy_navigation:
                response.accepted = False
                response.phase = 'REJECTED'
                response.message = (
                    'Existing router/Nav2 ownership is active for '
                    f'{busy_navigation}; cancel or finish those goals first'
                )
                return response
            if self.fleet_mode not in {'IDLE', 'UNKNOWN'}:
                response.accepted = False
                response.phase = 'REJECTED'
                response.message = (
                    f'Fleet must be IDLE before F2 start; current={self.fleet_mode}/'
                    f'{self.fleet_formation}'
                )
                return response

        if not self.router_client.wait_for_server(
            timeout_sec=self.router_wait_timeout_sec
        ):
            response.accepted = False
            response.phase = 'REJECTED'
            response.message = (
                f'Router action unavailable: {self.router_action_name}'
            )
            return response

        mode_ok, mode_message = self._request_column_ownership(mission_id)
        if not mode_ok:
            response.accepted = False
            response.phase = 'REJECTED'
            response.message = mode_message
            return response

        goal.pose.orientation = self._normalize_quaternion(goal.pose.orientation)
        if goal.header.stamp.sec == 0 and goal.header.stamp.nanosec == 0:
            goal.header.stamp = self.get_clock().now().to_msg()

        with self.lock:
            self.active = True
            self.phase = 'STAGING'
            self.detail = (
                f'Fleet ownership accepted; preparing V7.1 isolated continuous {self.continuous_formation_requested_shape_v7_1} formation'
                if self.continuous_formation_v7_1_enabled
                else (
                    'Fleet ownership accepted; preparing coupled rolling column'
                    if self.coupled_column_enabled
                    else (
                        'Fleet ownership accepted; staging followers sequentially with '
                        'adaptive Nav2 speed spacing'
                    )
                )
            )
            self.mission_id = mission_id
            self.leader_robot = leader

            # SELECTED-LEADER STAGE 2C
            #
            # Publish before any follower can later receive FORMATION ownership.
            # Transient-local QoS makes the mission leader available to follower
            # nodes even if they reconnect.
            self.continuous_formation_selected_leader_publisher_v7_1.publish(
                String(data=leader)
            )
            self.get_logger().warning(
                f'F2 V7.1 SELECTED LEADER PUBLISHED | '
                f'mission={mission_id} | leader={leader}'
            )

            self.ordered_robots = [leader] + [
                robot_id for robot_id in self.robot_ids if robot_id != leader
            ]
            self.spacing_m = spacing
            self.leader_goal = goal
            self.last_error = ''
            self.started_wall = time.monotonic()
            self.completed_wall = 0.0
            self.mission_terminalized = False
            self.ownership_confirmed = False
            self.cancel_event.clear()
            self.paused_by_f2.clear()
            self.predictive_acquisition_hold_robots_v6_12_2.clear()
            self.predictive_acquisition_hold_reason_v6_12_2 = ''
            self.continuous_formation_hold_robots_v7_1.clear()
            self.continuous_formation_hold_reason_v7_1 = ''
            self.continuous_formation_hold_candidate_since_v7_1 = None
            self.continuous_formation_last_targets_v7_1.clear()
            self.continuous_formation_last_target_wall_v7_1.clear()
            self.continuous_formation_follower_errors_v7_1.clear()
            self.continuous_formation_pose_missing_since_v7_1 = {robot_id: None for robot_id in self.robot_ids}
            self.continuous_formation_histories_v7_1 = {robot_id: [] for robot_id in self.robot_ids}
            self.continuous_formation_history_lengths_v7_1 = {robot_id: 0.0 for robot_id in self.robot_ids}
            self.continuous_formation_initial_relative_v7_1.clear()
            self.continuous_formation_last_log_wall_v7_1 = 0.0
            self.current_tickets.clear()
            self.route_style_paused_tickets.clear()
            self.route_style_pause_failures.clear()
            self.fleet_front_pause_active = False
            self.fleet_front_resume_clear_since_wall = None
            self._reset_coordinated_pause_resume_state_locked()
            self.fleet_front_pause_cycle = 0
            self.hold_reason = ''
            self.hold_clear_since_wall = None
            self.retry_hold_active = False
            self.retry_hold_reason = ''
            self.retry_hold_robot = ''
            self.leader_retry_attempt = 0
            self.leader_pose_acceptance_used = False
            self.leader_position_error_m = None
            self.leader_yaw_error_rad = None
            self.follower_retry_attempts = {
                robot_id: 0 for robot_id in self.robot_ids
            }
            self.finalization_hold_active = False
            self.finalization_active_robot = ''
            self.finalization_hold_reason = ''
            self.finalization_stage = ''
            self.finalization_continuation_robots.clear()
            self.finalization_handoff_heading = None
            self.finalization_handoff_release_distance = 0.0
            self.finalization_handoff_ready = False
            self.finalization_handoff_last_log_wall = 0.0
            self.strict_finalization_stage_active = False
            self.pre_slot_targets.clear()
            self.formation_anchor_pose = None
            self.formation_anchor_position_shift_m = None
            self.formation_anchor_yaw_shift_rad = None
            self.last_targets.clear()
            self.previous_predecessor_xy.clear()
            self.initial_poses.clear()
            self.released_followers.clear()
            self.coupled_mode_active = False
            self.coupled_initial_heading = 0.0
            self.coupled_initial_offsets.clear()
            self.coupled_leader_trajectory.clear()
            self.coupled_trajectory_length_m = 0.0
            self.coupled_acquisition_progress = 0.0
            self.coupled_last_speed_percent = {
                robot_id: 100.0 for robot_id in self.robot_ids
            }
            self.coupled_last_speed_log_wall = 0.0
            speed_now = time.monotonic()
            self.sequential_last_speed_update_wall = {
                robot_id: speed_now for robot_id in self.robot_ids
            }
            self.sequential_last_speed_log_wall = 0.0

            self.worker = threading.Thread(
                target=self._mission_worker,
                name=f'omokai_f2_{mission_id}',
                daemon=True,
            )
            self.worker.start()

        response.accepted = True
        response.phase = 'STAGING'
        response.message = (
            f'F2 column mission {mission_id!r} accepted; leader={leader}, '
            f'spacing={spacing:.2f}m. '
            + (
                'V7.1 isolated moving-slot followers will roll continuously behind normal Robot 1 Nav2.'
                if self.continuous_formation_v7_1_enabled
                else (
                    'Coupled rolling acquisition will start leader and followers together.'
                    if self.coupled_column_enabled
                    else 'Followers stage before leader motion.'
                )
            )
        )
        self._publish_status()
        return response

    def _continuous_formation_shape_request_cb_v7_1(self, msg: String) -> None:
        requested = str(msg.data).strip().upper()
        if requested not in {'COLUMN', 'WEDGE'}:
            self.get_logger().warning(
                f'F2 V7.1 SHAPE REQUEST REJECTED | requested={requested!r} | allowed=COLUMN,WEDGE'
            )
            return
        with self.lock:
            previous = self.continuous_formation_requested_shape_v7_1
            self.continuous_formation_requested_shape_v7_1 = requested
        if requested != previous:
            self.get_logger().warning(
                f'F2 V7.1 SHAPE TRANSITION REQUESTED | {previous}->{requested}'
            )

    def _continuous_formation_publish_owner_v7_1(self, robot_id: str, owner: str) -> None:
        token = str(owner).strip().upper() or 'NAV2'
        with self.lock:
            previous = self.continuous_formation_last_owner_v7_1.get(robot_id, '')
            self.continuous_formation_last_owner_v7_1[robot_id] = token
        publisher = self.continuous_formation_owner_publishers_v7_1.get(robot_id)
        if publisher is not None:
            publisher.publish(String(data=token))
        if token != previous:
            self.get_logger().info(
                f'F2 V7.1 FOLLOWER OWNER | robot={robot_id} | {previous or "UNKNOWN"}->{token}'
            )

    def _continuous_formation_release_followers_to_nav2_v7_1(self) -> None:
        with self.lock:
            followers = list(self.ordered_robots[1:])
        for robot_id in followers:
            self._continuous_formation_publish_owner_v7_1(robot_id, 'NAV2')

    def _continuous_formation_reset_history_v7_1(self, robot_id: str, pose: Pose) -> None:
        with self.lock:
            self.continuous_formation_histories_v7_1[robot_id] = [(0.0, self._copy_pose(pose))]
            self.continuous_formation_history_lengths_v7_1[robot_id] = 0.0

    def _continuous_formation_record_pose_v7_1(self, robot_id: str, pose: Pose) -> None:
        with self.lock:
            history = list(self.continuous_formation_histories_v7_1.get(robot_id, []))
            length = float(self.continuous_formation_history_lengths_v7_1.get(robot_id, 0.0))
        if not history:
            self._continuous_formation_reset_history_v7_1(robot_id, pose)
            return
        previous = history[-1][1]
        delta = self._distance(previous, pose)
        if delta < self.continuous_formation_history_sample_m_v7_1:
            return
        length += delta
        history.append((length, self._copy_pose(pose)))
        min_s = max(0.0, length - self.continuous_formation_history_max_m_v7_1)
        while len(history) > 2 and history[1][0] < min_s:
            history.pop(0)
        with self.lock:
            self.continuous_formation_histories_v7_1[robot_id] = history
            self.continuous_formation_history_lengths_v7_1[robot_id] = length

    def _continuous_formation_history_pose_v7_1(self, robot_id: str, back_distance: float) -> Optional[Pose]:
        with self.lock:
            history = [(float(s), self._copy_pose(p)) for s, p in self.continuous_formation_histories_v7_1.get(robot_id, [])]
            current_s = float(self.continuous_formation_history_lengths_v7_1.get(robot_id, 0.0))
        if not history:
            return None
        requested_s = current_s - max(0.0, float(back_distance))
        if requested_s <= history[0][0]:
            base_s, base = history[0]
            heading = self._yaw_from_quaternion(base.orientation)
            if len(history) >= 2:
                nxt = history[1][1]
                dx = float(nxt.position.x) - float(base.position.x)
                dy = float(nxt.position.y) - float(base.position.y)
                if math.hypot(dx, dy) >= 1e-4:
                    heading = math.atan2(dy, dx)
            extra = max(0.0, base_s - requested_s)
            result = self._copy_pose(base)
            result.position.x = float(base.position.x) - extra * math.cos(heading)
            result.position.y = float(base.position.y) - extra * math.sin(heading)
            result.position.z = 0.0
            result.orientation = self._quaternion_from_yaw(heading)
            return result
        for index in range(1, len(history)):
            s1, p1 = history[index - 1]
            s2, p2 = history[index]
            if requested_s > s2:
                continue
            span = max(1e-6, s2 - s1)
            ratio = min(1.0, max(0.0, (requested_s - s1) / span))
            x1 = float(p1.position.x); y1 = float(p1.position.y)
            x2 = float(p2.position.x); y2 = float(p2.position.y)
            heading = math.atan2(y2 - y1, x2 - x1) if math.hypot(x2 - x1, y2 - y1) >= 1e-4 else self._yaw_from_quaternion(p2.orientation)
            result = Pose()
            result.position.x = x1 + ratio * (x2 - x1)
            result.position.y = y1 + ratio * (y2 - y1)
            result.position.z = 0.0
            result.orientation = self._quaternion_from_yaw(heading)
            return result
        return self._copy_pose(history[-1][1])

    def _continuous_formation_motion_heading_v7_1(self, robot_id: str, fallback: Pose) -> float:
        with self.lock:
            history = list(self.continuous_formation_histories_v7_1.get(robot_id, [])[-3:])
        if len(history) >= 2:
            p0 = history[-2][1]; p1 = history[-1][1]
            dx = float(p1.position.x) - float(p0.position.x)
            dy = float(p1.position.y) - float(p0.position.y)
            if math.hypot(dx, dy) >= 1e-4:
                return math.atan2(dy, dx)
        return self._yaw_from_quaternion(fallback.orientation)

    def _continuous_formation_capture_initial_relative_v7_1(self, order: List[str], initial: Dict[str, Pose]) -> None:
        # GitHub-style leader-centric geometry, adapted to a FRONT leader. Both
        # followers start from their actual offset relative to Robot 1, then the
        # offset morphs continuously into the requested column/wedge slot. This
        # avoids making Robot 3 chase Robot 2's initially opposite-side spawn.
        relative: Dict[str, Tuple[float, float]] = {}
        leader = order[0]
        anchor = initial[leader]
        heading = self._yaw_from_quaternion(anchor.orientation)
        c = math.cos(heading); sn = math.sin(heading)
        for index in range(1, len(order)):
            robot_id = order[index]
            follower = initial[robot_id]
            dx = float(follower.position.x) - float(anchor.position.x)
            dy = float(follower.position.y) - float(anchor.position.y)
            relative[robot_id] = (dx * c + dy * sn, -dx * sn + dy * c)
        with self.lock:
            self.continuous_formation_initial_relative_v7_1 = relative
        self.get_logger().warning(
            'F2 V7.1 ROLLING FORMATION ACQUISITION ARMED | '
            f'blend_distance={self.continuous_formation_acquisition_distance_m_v7_1:.2f}m | '
            f'initial_predecessor_relative={relative}'
        )

    def _continuous_formation_carried_initial_target_v7_1(self, robot_id: str, predecessor: str, predecessor_pose: Pose) -> Pose:
        with self.lock:
            longitudinal, lateral = self.continuous_formation_initial_relative_v7_1.get(robot_id, (0.0, 0.0))
        heading = self._continuous_formation_motion_heading_v7_1(predecessor, predecessor_pose)
        c = math.cos(heading); sn = math.sin(heading)
        result = Pose()
        result.position.x = float(predecessor_pose.position.x) + longitudinal * c - lateral * sn
        result.position.y = float(predecessor_pose.position.y) + longitudinal * sn + lateral * c
        result.position.z = 0.0
        result.orientation = self._quaternion_from_yaw(heading)
        return result

    def _continuous_formation_final_target_v7_1(self, index: int, leader_goal: PoseStamped, spacing: float, shape: str) -> Pose:
        leader = leader_goal.pose
        heading = self._yaw_from_quaternion(leader.orientation)
        if shape == 'WEDGE':
            back = math.sqrt(3.0) * 0.5 * spacing
            lateral = 0.5 * spacing * (1.0 if index == 1 else -1.0)
            result = Pose()
            result.position.x = float(leader.position.x) - back * math.cos(heading) - lateral * math.sin(heading)
            result.position.y = float(leader.position.y) - back * math.sin(heading) + lateral * math.cos(heading)
            result.position.z = 0.0
            result.orientation = self._quaternion_from_yaw(heading)
            return result
        return self._slot_from_pose(leader, heading, float(index) * spacing)

    # OMOKAI_F2_CANONICAL_R1_TRAIL_HYBRID_V1_TARGET_GEOMETRY
    # OMOKAI_F2_CANONICAL_R1_TRAIL_HYBRID_V1_RAW_TARGET_COMPAT_HOTFIX
    # Coordinator heartbeat/finalization target only.
    #
    # IMPORTANT:
    # The active R2/R3 ControllerServer FormationController remains the owner of
    # canonical Hybrid control:
    #   R2 = R1 travelled trail - 0.50 m
    #   R3 = same R1 travelled trail - 1.00 m, with actual-R2 ordering clamp
    #
    # This coordinator helper intentionally uses only the baseline V7.1 history
    # API that is guaranteed to exist in the exact user's coordinator. It must
    # not depend on optional V7.1.3 Python attributes/helpers.
    def _continuous_formation_raw_target_v7_1(self, index: int, order: List[str], poses: Dict[str, Pose], spacing: float, shape: str) -> Optional[Pose]:
        robot_id = order[index]
        leader = order[0]
        if shape == 'WEDGE':
            leader_pose = poses.get(leader)
            if leader_pose is None:
                return None
            heading = self._continuous_formation_motion_heading_v7_1(leader, leader_pose)
            back = math.sqrt(3.0) * 0.5 * spacing
            lateral = 0.5 * spacing * (1.0 if index == 1 else -1.0)
            result = Pose()
            result.position.x = float(leader_pose.position.x) - back * math.cos(heading) - lateral * math.sin(heading)
            result.position.y = float(leader_pose.position.y) - back * math.sin(heading) + lateral * math.cos(heading)
            result.position.z = 0.0
            result.orientation = self._quaternion_from_yaw(heading)
            return result

        # COLUMN coordinator heartbeat/finalization geometry:
        # R2 = 0.50 m behind R1's actual retained travelled trajectory.
        # R3 = 1.00 m behind the same R1 trajectory.
        #
        # The stronger actual-R2 ordering constraint remains inside the active
        # C++ Hybrid FormationController and is not duplicated here.
        return self._continuous_formation_history_pose_v7_1(
            leader, float(index) * spacing
        )

    @staticmethod
    def _continuous_formation_smoothstep_v7_1(value: float) -> float:
        x = min(1.0, max(0.0, float(value)))
        return x * x * (3.0 - 2.0 * x)

    def _continuous_formation_blend_pose_v7_1(self, first: Pose, second: Pose, weight: float) -> Pose:
        w = self._continuous_formation_smoothstep_v7_1(weight)
        result = Pose()
        result.position.x = (1.0 - w) * float(first.position.x) + w * float(second.position.x)
        result.position.y = (1.0 - w) * float(first.position.y) + w * float(second.position.y)
        result.position.z = 0.0
        y0 = self._yaw_from_quaternion(first.orientation)
        y1 = self._yaw_from_quaternion(second.orientation)
        result.orientation = self._quaternion_from_yaw(y0 + w * self._angle_difference(y1, y0))
        return result

    def _continuous_formation_slew_target_v7_1(self, robot_id: str, raw_target: Pose) -> PoseStamped:
        now = time.monotonic()
        desired = self._stamped(raw_target)
        with self.lock:
            previous = self.continuous_formation_last_targets_v7_1.get(robot_id)
            previous_wall = self.continuous_formation_last_target_wall_v7_1.get(robot_id, now)
        if previous is None:
            result = desired
        else:
            dt = max(1e-3, now - previous_wall)
            max_distance = self.continuous_formation_target_slew_mps_v7_1 * dt
            dx = float(desired.pose.position.x) - float(previous.pose.position.x)
            dy = float(desired.pose.position.y) - float(previous.pose.position.y)
            distance = math.hypot(dx, dy)
            ratio = 1.0 if distance <= max_distance else max_distance / max(distance, 1e-9)
            result = self._copy_pose_stamped(previous)
            result.header.stamp = self.get_clock().now().to_msg()
            result.pose.position.x = float(previous.pose.position.x) + ratio * dx
            result.pose.position.y = float(previous.pose.position.y) + ratio * dy
            y0 = self._yaw_from_quaternion(previous.pose.orientation)
            y1 = self._yaw_from_quaternion(desired.pose.orientation)
            max_yaw = self.continuous_formation_target_yaw_slew_radps_v7_1 * dt
            dyaw = min(max_yaw, max(-max_yaw, self._angle_difference(y1, y0)))
            result.pose.orientation = self._quaternion_from_yaw(y0 + dyaw)
        with self.lock:
            self.continuous_formation_last_targets_v7_1[robot_id] = self._copy_pose_stamped(result)
            self.continuous_formation_last_target_wall_v7_1[robot_id] = now
        return result

    def _continuous_formation_pairwise_status_cb_v1_13(
        self,
        robot_id: str,
        msg: Vector3Stamped,
    ) -> None:
        with self.lock:
            self.hybrid_v1_13_pairwise_status[robot_id] = (
                str(msg.header.frame_id),
                abs(float(msg.vector.x)),
                float(msg.vector.y),
                float(msg.vector.z),
                time.monotonic(),
            )

    def _continuous_formation_publish_rejoin_active_v1_13(self, active: bool) -> None:
        msg = Bool()
        msg.data = bool(active)
        self.hybrid_v1_13_rejoin_active_pub.publish(msg)

    def _continuous_formation_recovery_owned_v1_13(self, robot_id: str) -> bool:
        with self.lock:
            view = self.robots.get(robot_id)
        if view is None or not view.pose_ready or not view.localization_ready:
            return True
        token = self._navigation_state_token(view.navigation_state)
        return token in self.unsafe_navigation_states

    def _continuous_formation_obstacle_stall_robot_v1_13(
        self,
        order: List[str],
    ) -> Optional[str]:
        now = time.monotonic()
        with self.lock:
            status = dict(self.hybrid_v1_13_pairwise_status)
            attempts = dict(self.hybrid_v1_13_rejoin_attempts)
            cooldown = dict(self.hybrid_v1_13_rejoin_cooldown_until)
        # Downstream-first: if both ever report a stall, recover R3 before R2 so
        # the hierarchical R2-progress ordering cannot be broken by R3.
        for robot_id in reversed(order[1:]):
            mode, error, _e_long, _e_lat, wall = status.get(
                robot_id,
                ('WAIT', math.inf, math.inf, math.inf, 0.0),
            )
            if (
                mode not in ('HYBRID_OBSTACLE_CONSTRAINED', 'HYBRID_OBSTACLE_STALL')
                or now - wall > 0.80
            ):
                continue
            if attempts.get(robot_id, 0) >= 2 or now < cooldown.get(robot_id, 0.0):
                continue
            if self._continuous_formation_recovery_owned_v1_13(robot_id):
                continue
            if error < 0.30:
                continue
            return robot_id
        return None

    def _continuous_formation_nav2_rejoin_v1_13(
        self,
        robot_id: str,
        order: List[str],
        goal: PoseStamped,
        spacing: float,
    ) -> Tuple[bool, str]:
        with self.lock:
            frozen_target = self.continuous_formation_last_targets_v7_1.get(robot_id)
            if frozen_target is None:
                frozen_target = self.last_targets.get(robot_id)
            if frozen_target is not None:
                frozen_target = self._copy_pose_stamped(frozen_target)
            self.hybrid_v1_13_rejoin_attempts[robot_id] = (
                self.hybrid_v1_13_rejoin_attempts.get(robot_id, 0) + 1
            )
            attempt = self.hybrid_v1_13_rejoin_attempts[robot_id]

        if frozen_target is None:
            return False, f'V1.13 no R1-trail rejoin target for {robot_id}'

        if self._continuous_formation_recovery_owned_v1_13(robot_id):
            return True, f'{robot_id} localization recovery owns motion; rejoin deferred'

        self._continuous_formation_publish_rejoin_active_v1_13(True)
        self.get_logger().warning(
            'OMOKAI HYBRID V1.16 PROACTIVE NAV2 MPPI REJOIN START | '
            f'robot={robot_id} | attempt={attempt}/2 | '
            f'target=({frozen_target.pose.position.x:.3f},'
            f'{frozen_target.pose.position.y:.3f}) | '
            'source=FROZEN_CURRENT_R1_TRAIL_SLOT | '
            'planner=NORMAL_NAV2 | MPPI=NORMAL | COLLISION_MONITOR=UNCHANGED | '
            'formation_direct_chase=DISABLED_DURING_REJOIN'
        )

        # Release only this follower from the formation driver. Other followers
        # keep receiving normal moving R1-trail targets while the blocked robot's
        # standard NavigateToPose planner chooses a collision-free detour.
        self._continuous_formation_publish_owner_v7_1(robot_id, 'NAV2')
        ticket = self._send_goal(robot_id, frozen_target, 'v1_13_obstacle_nav2_rejoin')
        if not self._wait_for_acceptance(ticket):
            self._continuous_formation_publish_rejoin_active_v1_13(False)
            self._continuous_formation_publish_owner_v7_1(robot_id, 'SENDING')
            self._continuous_formation_publish_owner_v7_1(robot_id, 'FORMATION')
            return False, ticket.error or f'{robot_id} V1.13 rejoin goal rejected'

        deadline = time.monotonic() + 35.0
        last_loop = time.monotonic()
        while True:
            if self.cancel_event.is_set():
                self._cancel_ticket_direct(
                    ticket,
                    'Fleet cancel during V1.13 obstacle rejoin',
                    self.leader_cancel_result_grace_sec,
                )
                self._continuous_formation_publish_rejoin_active_v1_13(False)
                return False, 'fleet cancel during V1.13 obstacle rejoin'

            now = time.monotonic()
            loop_dt = max(0.0, now - last_loop)
            last_loop = now
            self._synchronize_holds()

            # Preserve the normal V1.6 trail heartbeat for the rest of the
            # convoy; owner=NAV2 prevents these target messages from commanding
            # the detouring follower.
            self._continuous_formation_publish_targets_v7_1(
                order, goal, spacing, force_final=False
            )
            for follower_id in order[1:]:
                if follower_id == robot_id:
                    self._continuous_formation_publish_owner_v7_1(follower_id, 'NAV2')
                else:
                    token = 'PAUSED' if self._continuous_formation_followers_should_pause_v7_1() else 'FORMATION'
                    self._continuous_formation_publish_owner_v7_1(follower_id, token)

            if self._movement_is_held() or self._continuous_formation_followers_should_pause_v7_1():
                deadline += loop_dt

            if ticket.result_event.is_set():
                if ticket.status == GoalStatus.STATUS_SUCCEEDED:
                    break
                if self._continuous_formation_recovery_owned_v1_13(robot_id):
                    self.get_logger().warning(
                        'OMOKAI HYBRID V1.13 NAV2 REJOIN DEFERRED TO LOCALIZATION RECOVERY | '
                        f'robot={robot_id} | action_status={ticket.status}'
                    )
                    self._continuous_formation_publish_rejoin_active_v1_13(False)
                    return True, 'localization recovery took ownership during rejoin'
                self._continuous_formation_publish_rejoin_active_v1_13(False)
                return False, ticket.error or f'{robot_id} rejoin ended status={ticket.status}'

            if now >= deadline:
                self._cancel_ticket_direct(
                    ticket,
                    'V1.13 obstacle rejoin timeout',
                    self.leader_cancel_result_grace_sec,
                )
                self._continuous_formation_publish_rejoin_active_v1_13(False)
                return False, f'{robot_id} V1.13 obstacle rejoin timed out'

            time.sleep(self.continuous_formation_control_period_v7_1)

        # A fresh formation FollowPath action re-captures anchors from the
        # follower's post-detour physical pose. No /initialpose is published.
        self._continuous_formation_publish_rejoin_active_v1_13(False)
        self._continuous_formation_publish_targets_v7_1(
            order, goal, spacing, force_final=False
        )
        self._continuous_formation_publish_owner_v7_1(robot_id, 'SENDING')
        time.sleep(0.05)
        self._continuous_formation_publish_owner_v7_1(robot_id, 'FORMATION')
        with self.lock:
            self.hybrid_v1_13_rejoin_cooldown_until[robot_id] = time.monotonic() + 6.0
        self.get_logger().warning(
            'OMOKAI HYBRID V1.13 NAV2 REJOIN SUCCEEDED | '
            f'robot={robot_id} | action=NORMAL_NAV2_DETOUR_COMPLETE | '
            'formation=REARMED_WITH_FRESH_ANCHORS | R1_TRAIL_GEOMETRY=PRESERVED'
        )
        return True, 'rejoin succeeded'

    def _continuous_formation_publish_moving_terminal_v1_17(
        self,
        active: bool,
    ) -> None:
        msg = Bool()
        msg.data = bool(active)
        self.hybrid_v1_17_moving_terminal_pub.publish(msg)

    def _continuous_formation_publish_preterminal_slot_settle_v1_16(
        self,
        active: bool,
    ) -> None:
        msg = Bool()
        msg.data = bool(active)
        self.hybrid_v1_16_preterminal_slot_pub.publish(msg)

    def _continuous_formation_slots_ready_v1_16(
        self,
        order: List[str],
    ) -> Tuple[bool, str]:
        """Require both followers inside the normal 0.03 m component deadband."""
        now = time.monotonic()
        with self.lock:
            status = dict(self.hybrid_v1_13_pairwise_status)

        details: List[str] = []
        ready = True
        for robot_id in order[1:]:
            mode, error, e_long, e_lat, wall = status.get(
                robot_id,
                ('WAIT', math.inf, math.inf, math.inf, 0.0),
            )
            fresh = wall > 0.0 and now - wall <= 0.50
            robot_ready = (
                fresh
                and mode in ('HYBRID_TRACK', 'HYBRID_CATCHUP')
                and error <= 0.045
                and abs(e_long) <= 0.030
                and abs(e_lat) <= 0.030
            )
            ready = ready and robot_ready
            details.append(
                f'{robot_id}:{mode}:err={error:.3f},long={e_long:.3f},lat={e_lat:.3f},'
                f'fresh={fresh},ready={robot_ready}'
            )
        return ready, ';'.join(details)

    def _continuous_formation_publish_terminal_yaw_only_v1_12(
        self,
        active: bool,
    ) -> None:
        msg = Bool()
        msg.data = bool(active)
        self.hybrid_terminal_yaw_only_pub_v1_12.publish(msg)

    @staticmethod
    def _continuous_formation_copy_pose_v1_12(source: Pose) -> Pose:
        pose = Pose()
        pose.position.x = float(source.position.x)
        pose.position.y = float(source.position.y)
        pose.position.z = float(source.position.z)
        pose.orientation.x = float(source.orientation.x)
        pose.orientation.y = float(source.orientation.y)
        pose.orientation.z = float(source.orientation.z)
        pose.orientation.w = float(source.orientation.w)
        return pose

    def _continuous_formation_freeze_followers_v1_12(
        self,
        order: List[str],
    ) -> Optional[Dict[str, Pose]]:
        frozen: Dict[str, Pose] = {}
        for robot_id in order[1:]:
            actual = self._robot_pose(robot_id)
            if actual is None:
                return None
            frozen[robot_id] = self._continuous_formation_copy_pose_v1_12(actual)
        return frozen

    def _continuous_formation_publish_yaw_only_targets_v1_12(
        self,
        order: List[str],
        frozen: Dict[str, Pose],
        leader_yaw_pose: Pose,
        goal: PoseStamped,
    ) -> Tuple[Dict[str, PoseStamped], Dict[str, Optional[float]]]:
        targets: Dict[str, PoseStamped] = {}
        errors: Dict[str, Optional[float]] = {}

        for robot_id in order[1:]:
            frozen_pose = frozen.get(robot_id)
            actual = self._robot_pose(robot_id)
            if frozen_pose is None or actual is None:
                errors[robot_id] = None
                continue

            target = PoseStamped()
            target.header = goal.header

            # Position is frozen to the follower's ACTUAL physical trail-stop
            # pose. It never becomes a point behind R1.
            target.pose.position.x = float(frozen_pose.position.x)
            target.pose.position.y = float(frozen_pose.position.y)
            target.pose.position.z = float(frozen_pose.position.z)

            # OMOKAI_F2_V1_17_4_S1Q_FINAL_GOAL_YAW_TARGET
            #
            # Position remains frozen to this follower's ACTUAL physical
            # historical-trail stop. Orientation is NOT copied from Robot 1's
            # live yaw anymore. Both followers receive the original R1 goal
            # quaternion and independently converge to that desired yaw.
            target.pose.orientation.x = float(goal.pose.orientation.x)
            target.pose.orientation.y = float(goal.pose.orientation.y)
            target.pose.orientation.z = float(goal.pose.orientation.z)
            target.pose.orientation.w = float(goal.pose.orientation.w)

            self.continuous_formation_target_publishers_v7_1[robot_id].publish(target)
            self._record_target(robot_id, target)
            targets[robot_id] = target

            # This is displacement away from the frozen trail-stop position,
            # not distance to any behind-R1 slot.
            errors[robot_id] = self._distance(actual, frozen_pose)

        with self.lock:
            self.continuous_formation_follower_errors_v7_1 = dict(errors)
        return targets, errors

    def _continuous_formation_publish_targets_v7_1(self, order: List[str], goal: PoseStamped, spacing: float, force_final: bool = False) -> Tuple[Dict[str, PoseStamped], Dict[str, Optional[float]]]:
        now = time.monotonic()
        poses: Dict[str, Pose] = {}
        for robot_id in order:
            pose = self._robot_pose(robot_id)
            if pose is not None:
                poses[robot_id] = pose
                self._continuous_formation_record_pose_v7_1(robot_id, pose)
                with self.lock:
                    self.continuous_formation_pose_missing_since_v7_1[robot_id] = None
            else:
                with self.lock:
                    if self.continuous_formation_pose_missing_since_v7_1.get(robot_id) is None:
                        self.continuous_formation_pose_missing_since_v7_1[robot_id] = now
        with self.lock:
            shape = self.continuous_formation_requested_shape_v7_1
            leader_distance = float(self.continuous_formation_history_lengths_v7_1.get(order[0], 0.0))
        targets: Dict[str, PoseStamped] = {}
        errors: Dict[str, Optional[float]] = {}
        for index in range(1, len(order)):
            robot_id = order[index]
            if force_final:
                raw = self._continuous_formation_final_target_v7_1(index, goal, spacing, shape)
            else:
                raw = self._continuous_formation_raw_target_v7_1(index, order, poses, spacing, shape)
                leader_pose = poses.get(order[0])
                if raw is not None and leader_pose is not None and leader_distance < self.continuous_formation_acquisition_distance_m_v7_1:
                    initial = self._continuous_formation_carried_initial_target_v7_1(robot_id, order[0], leader_pose)
                    raw = self._continuous_formation_blend_pose_v7_1(initial, raw, leader_distance / self.continuous_formation_acquisition_distance_m_v7_1)
            if raw is None:
                errors[robot_id] = None
                continue
            target = self._continuous_formation_slew_target_v7_1(robot_id, raw)
            self.continuous_formation_target_publishers_v7_1[robot_id].publish(target)
            self._record_target(robot_id, target)
            targets[robot_id] = target
            actual = poses.get(robot_id)
            errors[robot_id] = self._distance(actual, target.pose) if actual is not None else None
        with self.lock:
            self.continuous_formation_follower_errors_v7_1 = dict(errors)
        return targets, errors

    def _continuous_formation_worst_error_v7_1(self, errors: Dict[str, Optional[float]]) -> float:
        finite = [float(value) for value in errors.values() if value is not None and math.isfinite(float(value))]
        if len(finite) != len(errors):
            return self.continuous_formation_hard_error_m_v7_1
        return max(finite, default=0.0)

    # OMOKAI_F2_NAV2_PAIRWISE_TRAIL_V3_COUPLED_PACE
    # OMOKAI_F2_CANONICAL_R1_TRAIL_HYBRID_V1_NO_OLD_LEADER_PERCENT
    # V1.2 NOTE: this replacement also removes the embedded V3 30/70 pairwise
    # SpeedLimit governor because that governor lived in this function.
    def _continuous_formation_leader_percent_v7_1(
        self,
        worst_error: float,
    ) -> float:
        _ = worst_error
        return 100.0

    # OMOKAI_F2_CANONICAL_R1_TRAIL_HYBRID_V1_NO_SPACING_TRUE_HOLD
    def _continuous_formation_update_hold_v7_1(
        self,
        leader: str,
        worst_error: float,
        leader_percent: float,
    ) -> None:
        _ = leader, worst_error, leader_percent
        with self.lock:
            self.continuous_formation_hold_robots_v7_1.clear()
            self.continuous_formation_hold_reason_v7_1 = ''
            self.continuous_formation_hold_candidate_since_v7_1 = None

    def _continuous_formation_followers_should_pause_v7_1(self) -> bool:
        # A V7.1 catch-up true hold pauses the LEADER only so followers can
        # continue closing their moving slots. User pause / recovery / physical
        # safety still pauses followers immediately.
        with self.lock:
            fleet_pause = self.fleet_paused or self.fleet_mode == 'PAUSED'
            atomic_locked = (
                (self.atomic_phase_lock_active or self.atomic_resume_active)
                and not self.atomic_resume_followers_released
            )
        return fleet_pause or bool(self._unsafe_robots()) or atomic_locked

    def _continuous_formation_set_follower_owners_v7_1(self, order: List[str], active: bool) -> None:
        if not active:
            for robot_id in order[1:]:
                self._continuous_formation_publish_owner_v7_1(robot_id, 'NAV2')
            return
        paused = self._continuous_formation_followers_should_pause_v7_1()
        token = 'PAUSED' if paused else 'FORMATION'
        for robot_id in order[1:]:
            self._continuous_formation_publish_owner_v7_1(robot_id, token)

    def _continuous_formation_pose_missing_failure_v7_1(self, order: List[str]) -> Optional[str]:
        now = time.monotonic()
        failed: List[str] = []
        with self.lock:
            missing = dict(self.continuous_formation_pose_missing_since_v7_1)
            views = {robot_id: self.robots.get(robot_id) for robot_id in order}
        for robot_id in order:
            since = missing.get(robot_id)
            if since is None:
                continue
            view = views.get(robot_id)
            # OMOKAI_F2_HYBRID_V1_13_RECOVERY_AWARE_POSE_LOSS
            # Recovery supervisor + recovery gate own this interval. Reset the
            # pose-missing watchdog while localization is explicitly unavailable
            # or the router reports an existing unsafe/recovery state.
            if view is not None:
                token = self._navigation_state_token(view.navigation_state)
                if (not view.localization_ready) or token in self.unsafe_navigation_states:
                    with self.lock:
                        self.continuous_formation_pose_missing_since_v7_1[robot_id] = now
                    continue
            if now - float(since) >= self.continuous_formation_pose_missing_timeout_sec_v7_1:
                failed.append(robot_id)
        if failed:
            return 'V1.13 live formation pose unavailable outside localization recovery: ' + ','.join(failed)
        return None


    def _complete_continuous_formation_v7_1(self, leader: str, shape: str) -> None:
        self._continuous_formation_publish_rejoin_active_v1_13(False)
        self._continuous_formation_publish_preterminal_slot_settle_v1_16(False)
        self._continuous_formation_publish_moving_terminal_v1_17(False)
        self._continuous_formation_publish_terminal_yaw_only_v1_12(False)
        self._continuous_formation_release_followers_to_nav2_v7_1()
        self._reset_coupled_speed_limits()
        with self.lock:
            self.continuous_formation_hold_robots_v7_1.clear()
            self.continuous_formation_hold_reason_v7_1 = ''
            self.continuous_formation_hold_candidate_since_v7_1 = None
            self.mission_terminalized = True
            self.phase = 'SUCCEEDED'
            self.detail = f'V7.1 isolated continuous {shape} formation reached the Fleet goal'
            self.completed_wall = time.monotonic()
            self.active = False
            self.active_goal_robots.clear()
            self.current_tickets.clear()
            self.paused_by_f2.clear()
            self.released_followers = set(self.ordered_robots[1:])
        self.get_logger().warning(f'F2 V7.1 CONTINUOUS FORMATION SUCCEEDED | mission={self.mission_id} | leader={leader} | shape={shape} | spacing={self.spacing_m:.2f}m')
        self._release_fleet_ownership()
        self._publish_status()

    def _run_continuous_formation_v7_1(self, leader: str, order: List[str], goal: PoseStamped, spacing: float) -> None:
        if not self._wait_for_ownership_confirmation(5.0):
            self._fail_mission('fleet ownership was not observed on /omokai/fleet/state')
            return
        self._continuous_formation_publish_terminal_yaw_only_v1_12(False)
        initial: Dict[str, Pose] = {}
        for robot_id in order:
            pose = self._robot_pose(robot_id)
            if pose is None:
                self._fail_mission(f'no live pose for {robot_id} before V7.1 start')
                return
            initial[robot_id] = pose
            self._continuous_formation_reset_history_v7_1(robot_id, pose)
        self._continuous_formation_capture_initial_relative_v7_1(order, initial)
        with self.lock:
            self.continuous_formation_last_targets_v7_1.clear()
            self.continuous_formation_last_target_wall_v7_1.clear()
            self.continuous_formation_follower_errors_v7_1.clear()
            self.continuous_formation_hold_robots_v7_1.clear()
            self.continuous_formation_hold_reason_v7_1 = ''
            self.continuous_formation_hold_candidate_since_v7_1 = None
            self.continuous_formation_active_shape_v7_1 = self.continuous_formation_requested_shape_v7_1
        for robot_id in order[1:]:
            self._continuous_formation_publish_owner_v7_1(robot_id, 'SENDING')
        self._continuous_formation_publish_targets_v7_1(order, goal, spacing, force_final=False)

        # OMOKAI_F2_NAV2_FORMATION_CONTROLLER_GITHUB03_TRIAL_V1
        # Arm R2/R3 ControllerServer formation actions BEFORE R1 NavigateToPose.
        # Their driver starts FollowPath directly; no follower global planner runs.
        self._continuous_formation_set_follower_owners_v7_1(order, True)
        with self.lock:
            self.released_followers = set(order[1:])
            self._nav2_form_github03_state = 'SLOW'
            self._nav2_form_github03_release_since = None
            self._nav2_form_motion_sync_since_v2 = None
            self._nav2_form_startup_sync_complete_v2 = False
            self._nav2_form_motion_sync_log_wall_v2 = 0.0

        # OMOKAI_F2_CANONICAL_R1_TRAIL_HYBRID_V1_NO_30PCT_PREARM
        # Reset any old ControllerServer SpeedLimit authority to 100%. The physical
        # pace proxy is driven independently by the Hybrid V1 pace manager.
        self._v6_12_publish_speed_limits(
            {robot_id: 100.0 for robot_id in order},
            hard=True,
        )
        self.get_logger().warning(
            'F2 CANONICAL R1 TRAIL HYBRID V1 FOLLOWERS ARMED BEFORE R1 | '
            f'followers={order[1:]} | controller=CanonicalR1TrailHybridV1 | '
            'geometry=ONE_R1_TRAIL | R3_ordering=R2_ACTUAL_PROGRESS_ONLY | '
            'continuous_start=TRUE | point_chase=FALSE | '
            'old_speedlimit_authority=DISABLED | physical_pace_proxy=TRUE | '
            'predictive_merge=FALSE | capture_handoff=FALSE | spacing_true_hold=FALSE'
        )

        self._record_target(leader, goal)
        leader_ticket = self._send_goal(leader, goal, 'v7_1_leader_nav2_goal')
        if not self._wait_for_acceptance(leader_ticket):
            self._continuous_formation_release_followers_to_nav2_v7_1()
            self._fail_mission(leader_ticket.error or f'{leader} V7.1 leader goal was rejected')
            return
        self.get_logger().warning(
            'F2 V7.1 CONTINUOUS OWNERSHIP ACQUIRED | '
            f'leader={leader}:NORMAL_NAV2 | followers={order[1:]}:NAV2_FORMATION_CONTROLLER | '
            'follower_global_planner=DISABLED_FOR_F2 | controller_server=FORMATION_PLUGIN'
        )
        self._set_phase('CONTINUOUS_FORMATION_TRACKING', f'V7.1 {self.continuous_formation_requested_shape_v7_1} moving-slot tracking active; spacing={spacing:.2f}m')
        deadline = time.monotonic() + self.leader_goal_timeout_sec
        last_loop = time.monotonic()
        leader_stable_since: Optional[float] = None

        terminal_yaw_only_v1_12 = False
        terminal_frozen_v1_12: Dict[str, Pose] = {}
        terminal_final_leader_pose_v1_12: Optional[Pose] = None

        # V1.13 terminal-motion estimator. It observes R1's live map pose only;
        # R1 remains the same normal NavigateToPose action.
        terminal_prev_leader_pose_v1_13: Optional[Pose] = self._robot_pose(leader)
        terminal_prev_leader_wall_v1_13 = time.monotonic()
        terminal_linear_ema_v1_13 = 0.0
        terminal_angular_ema_v1_13 = 0.0
        terminal_rotation_candidate_since_v1_14 = 0.0
        preterminal_slot_settle_v1_16 = False
        preterminal_slots_good_since_v1_16 = 0.0
        moving_terminal_sync_v1_17 = False
        leader_success_waiting_slots_logged_v1_17 = False

        # OMOKAI_STAGE2K_P1_1_TERMINAL_SLOT_READINESS
        #
        # Once the selected leader's Nav2 goal succeeds, followers may
        # continue normal Stage-2K moving-slot tracking until BOTH logical
        # followers are actually in their maintained slots.
        leader_success_waiting_slots_since_stage2k = 0.0
        with self.lock:
            self.hybrid_v1_13_rejoin_attempts = {robot_id: 0 for robot_id in self.robot_ids}
            self.hybrid_v1_13_rejoin_cooldown_until = {robot_id: 0.0 for robot_id in self.robot_ids}
        self._continuous_formation_publish_rejoin_active_v1_13(False)
        self._continuous_formation_publish_preterminal_slot_settle_v1_16(False)
        self._continuous_formation_publish_moving_terminal_v1_17(False)

        while True:
            if self.cancel_event.is_set():
                self._continuous_formation_release_followers_to_nav2_v7_1()
                self._cancel_mission('fleet cancel received during V7.1 formation')
                return
            now = time.monotonic(); loop_dt = max(0.0, now - last_loop); last_loop = now
            self._synchronize_holds()
            self._continuous_formation_set_follower_owners_v7_1(order, True)
            movement_held = self._movement_is_held() or self._continuous_formation_followers_should_pause_v7_1()
            if movement_held:
                deadline += loop_dt
            leader_action_succeeded_stage2k = (
                leader_ticket.result_event.is_set()
                and leader_ticket.status == GoalStatus.STATUS_SUCCEEDED
            )

            if now >= deadline and not leader_action_succeeded_stage2k:
                self._continuous_formation_release_followers_to_nav2_v7_1()
                self._fail_mission('V7.1 leader goal timed out')
                return
            if terminal_yaw_only_v1_12:
                leader_yaw_pose_v1_12 = terminal_final_leader_pose_v1_12
                if leader_yaw_pose_v1_12 is None:
                    leader_yaw_pose_v1_12 = self._robot_pose(leader)
                if leader_yaw_pose_v1_12 is None:
                    self._continuous_formation_release_followers_to_nav2_v7_1()
                    self._fail_mission(
                        'V1.12 lost Robot-1 pose during yaw-only terminal phase'
                    )
                    return
                self._continuous_formation_publish_terminal_yaw_only_v1_12(True)
                _, errors = self._continuous_formation_publish_yaw_only_targets_v1_12(
                    order,
                    terminal_frozen_v1_12,
                    leader_yaw_pose_v1_12,
                    goal,
                )
            else:
                self._continuous_formation_publish_terminal_yaw_only_v1_12(False)
                _, errors = self._continuous_formation_publish_targets_v7_1(
                    order, goal, spacing, force_final=False
                )
            if not terminal_yaw_only_v1_12:
                blocked_robot_v1_13 = self._continuous_formation_obstacle_stall_robot_v1_13(order)
                if blocked_robot_v1_13 is not None:
                    rejoin_ok_v1_13, rejoin_reason_v1_13 = self._continuous_formation_nav2_rejoin_v1_13(
                        blocked_robot_v1_13,
                        order,
                        goal,
                        spacing,
                    )
                    if not rejoin_ok_v1_13:
                        self._continuous_formation_release_followers_to_nav2_v7_1()
                        self._fail_mission(rejoin_reason_v1_13)
                        return
                    # Recompute live V1.6 targets after the bounded detour/rearm.
                    _, errors = self._continuous_formation_publish_targets_v7_1(
                        order, goal, spacing, force_final=False
                    )

            missing_reason = self._continuous_formation_pose_missing_failure_v7_1(order)
            if missing_reason:
                self._continuous_formation_release_followers_to_nav2_v7_1()
                self._fail_mission(missing_reason)
                return
            worst = self._continuous_formation_worst_error_v7_1(errors)
            leader_percent = self._continuous_formation_leader_percent_v7_1(worst)
            self._v6_12_publish_speed_limits(
                {robot_id: (leader_percent if robot_id == leader else 100.0) for robot_id in order},
                # Fast outer 1.0/0.3 state; physical acceleration remains downstream
                # in the existing Nav2 velocity_smoother.
                hard=True,
            )
            if not self.fleet_paused and not self._unsafe_robots():
                self._continuous_formation_update_hold_v7_1(leader, worst, leader_percent)
            leader_pose = self._robot_pose(leader)
            if leader_pose is None:
                continue

            pos_error_v1_12, yaw_error_v1_12 = self._pose_errors(
                leader_pose, goal.pose
            )

            # V1.13: detect the REAL rotation-dominant final maneuver instead
            # of waiting until R1 is already at <=0.20m. This is intentionally
            # conservative: it must be near the goal, retain a meaningful yaw
            # error, have low translational speed, and show actual angular motion.
            sample_now_v1_13 = time.monotonic()
            sample_dt_v1_13 = sample_now_v1_13 - terminal_prev_leader_wall_v1_13
            if terminal_prev_leader_pose_v1_13 is not None and sample_dt_v1_13 >= 0.03:
                sample_linear_v1_13 = self._distance(
                    terminal_prev_leader_pose_v1_13, leader_pose
                ) / sample_dt_v1_13
                sample_yaw_now_v1_13 = self._yaw_from_quaternion(leader_pose.orientation)
                sample_yaw_prev_v1_13 = self._yaw_from_quaternion(
                    terminal_prev_leader_pose_v1_13.orientation
                )
                sample_angular_v1_13 = abs(
                    self._angle_difference(
                        sample_yaw_now_v1_13, sample_yaw_prev_v1_13
                    )
                ) / sample_dt_v1_13
                alpha_v1_13 = 0.35
                terminal_linear_ema_v1_13 = (
                    alpha_v1_13 * sample_linear_v1_13
                    + (1.0 - alpha_v1_13) * terminal_linear_ema_v1_13
                )
                terminal_angular_ema_v1_13 = (
                    alpha_v1_13 * sample_angular_v1_13
                    + (1.0 - alpha_v1_13) * terminal_angular_ema_v1_13
                )
                terminal_prev_leader_pose_v1_13 = self._continuous_formation_copy_pose_v1_12(
                    leader_pose
                )
                terminal_prev_leader_wall_v1_13 = sample_now_v1_13

            # ============================================================
            # OMOKAI_F2_V1_17_4_S1H_CANONICAL_TRAIL_THROUGH_FINAL_BEND
            # ============================================================
            #
            # S1G proved the tangential startup merge works.
            #
            # The remaining failure occurred later, when V1.17 MOVING
            # terminal synchronization became active while R1 was still
            # translating through a sharp final bend.
            #
            # During translation the canonical travelled trail MUST own
            # follower geometry:
            #
            #   R2 -> exact R1 historical trail at -0.50 m
            #   R3 -> exact R1 historical trail at -1.00 m
            #
            # Therefore do NOT authorize the moving-terminal controller
            # while translation exists. In particular, do not inject live
            # R1 yaw into R2/R3 while their own historical trail slots are
            # still passing through a bend.
            #
            # The C++ moving-terminal implementation remains present for
            # rollback/history, but its authorization is held FALSE.
            #
            # Once R1 translation is essentially finished and R1 is still
            # rotating, S1H performs a DIRECT handoff to the existing S1E
            # frozen-XY phase-lock controller below.

            slots_ready_v1_17, slots_detail_v1_17 = (
                self._continuous_formation_slots_ready_v1_16(order)
            )

            # ==============================================================
            # OMOKAI_STAGE2K_P1_2_TERMINAL_MOVING_SLOT_YAW_SYNC
            # ==============================================================
            #
            # Stage 2K rule:
            #
            #   Leader still translating:
            #       normal moving-slot tracking.
            #
            #   Leader translation ~= zero and leader is naturally rotating:
            #
            #       slots NOT ready:
            #           KEEP follower translation authority
            #           + mirror the leader's live angular motion through the
            #             existing C++ moving-terminal controller.
            #
            #       slots ready:
            #           disable moving-terminal synchronization and allow the
            #           existing P1.1 frozen-XY terminal-yaw handoff below.
            #
            # This does NOT create a merge phase and does NOT change Nav2,
            # MotionLock, Collision Monitor, recovery, localization or the
            # FormationController.
            moving_terminal_candidate_v1_17 = (
                not terminal_yaw_only_v1_12
                and terminal_linear_ema_v1_13 <= 0.03
                and terminal_angular_ema_v1_13 >= 0.05
                and pos_error_v1_12 <= 0.30
                and yaw_error_v1_12 >= 0.10
            )

            moving_terminal_needed_stage2k_p1_2 = (
                moving_terminal_candidate_v1_17
                and not slots_ready_v1_17
            )

            if moving_terminal_needed_stage2k_p1_2:
                if not moving_terminal_sync_v1_17:
                    self.get_logger().warning(
                        'OMOKAI STAGE2K P1.2 MOVING TERMINAL SYNC ENTER | '
                        f'leader={leader} | '
                        f'followers={order[1:]} | '
                        f'leader_linear_ema={terminal_linear_ema_v1_13:.3f} | '
                        f'leader_angular_ema={terminal_angular_ema_v1_13:.3f} | '
                        f'leader_pos_error={pos_error_v1_12:.3f} | '
                        f'leader_yaw_error={yaw_error_v1_12:.3f} | '
                        f'slot_state={slots_detail_v1_17} | '
                        'followers=KEEP_TRANSLATION_PLUS_LIVE_YAW_SYNC'
                    )

                moving_terminal_sync_v1_17 = True

                # Publish every coordinator iteration. The C++ controller uses
                # a short heartbeat freshness window, so continuous publication
                # is intentional while this mode is active.
                self._continuous_formation_publish_moving_terminal_v1_17(
                    True
                )

            else:
                if moving_terminal_sync_v1_17:
                    exit_reason_stage2k_p1_2 = (
                        'SLOTS_READY'
                        if slots_ready_v1_17
                        else 'LEADER_LEFT_TERMINAL_ROTATION_WINDOW'
                    )

                    self.get_logger().warning(
                        'OMOKAI STAGE2K P1.2 MOVING TERMINAL SYNC EXIT | '
                        f'leader={leader} | '
                        f'reason={exit_reason_stage2k_p1_2} | '
                        f'slot_state={slots_detail_v1_17}'
                    )

                moving_terminal_sync_v1_17 = False

                self._continuous_formation_publish_moving_terminal_v1_17(
                    False
                )
            # ============================================================
            # OMOKAI_F2_V1_17_4_S1H_DIRECT_S1E_TERMINAL_PIVOT
            # ============================================================
            #
            # Clean ownership boundary:
            #
            #   R1 TRANSLATING:
            #       exact canonical historical trail owns R2/R3 motion.
            #
            #   R1 TRANSLATION ~= ZERO, R1 STILL ROTATING:
            #       freeze actual follower XY and hand directly to the
            #       existing S1E MIRROR_R1_PHASE_LOCK controller.
            #
            # There is intentionally NO translating MOVING_TERMINAL stage
            # between these two states.

            # OMOKAI_STAGE2K_P1_1_SLOT_READY_TERMINAL_GATE
            #
            # Yaw-only is a FINAL orientation operation. Do not remove
            # translational authority from Stage 2K until BOTH logical
            # followers are genuinely in their maintained slots.
            terminal_synchronized_pivot_v1_17_4_s1h = (
                not terminal_yaw_only_v1_12
                and slots_ready_v1_17
                and terminal_linear_ema_v1_13 <= 0.03
                and terminal_angular_ema_v1_13 >= 0.05
                and pos_error_v1_12 <= 0.30
                and yaw_error_v1_12 >= 0.10
            )

            if terminal_synchronized_pivot_v1_17_4_s1h:
                # Explicitly guarantee the translating moving-terminal
                # controller is OFF before enabling frozen-XY S1E.
                moving_terminal_sync_v1_17 = False
                self._continuous_formation_publish_moving_terminal_v1_17(False)
                self._continuous_formation_publish_preterminal_slot_settle_v1_16(False)

                frozen_v1_12 = (
                    self._continuous_formation_freeze_followers_v1_12(order)
                )

                if frozen_v1_12 is None:
                    self._continuous_formation_release_followers_to_nav2_v7_1()
                    self._fail_mission(
                        'S1H could not freeze live follower trail positions'
                    )
                    return

                terminal_frozen_v1_12 = frozen_v1_12
                terminal_yaw_only_v1_12 = True

                self._continuous_formation_publish_terminal_yaw_only_v1_12(
                    True
                )

                self.get_logger().warning(
                    'OMOKAI S1H DIRECT S1E TERMINAL PIVOT AUTHORIZED | '
                    f'leader_pos_error={pos_error_v1_12:.3f}m | '
                    f'leader_yaw_error={yaw_error_v1_12:.3f}rad | '
                    f'leader_linear_ema={terminal_linear_ema_v1_13:.3f}mps | '
                    f'leader_angular_ema={terminal_angular_ema_v1_13:.3f}radps | '
                    f'slot_state={slots_detail_v1_17} | '
                    'TRANSLATING_MOVING_TERMINAL=DISABLED | '
                    'R2_R3_POSITION=FROZEN_ACTUAL_TRAIL_STOP | '
                    'follower_linear=ZERO | '
                    'follower_yaw=S1E_LIVE_R1_PHASE_LOCK'
                )

            if leader_ticket.result_event.is_set():
                if leader_ticket.status == GoalStatus.STATUS_SUCCEEDED:
                    terminal_final_leader_pose_v1_12 = (
                        self._continuous_formation_copy_pose_v1_12(
                            leader_pose
                        )
                    )

                    if not terminal_yaw_only_v1_12:
                        (
                            success_slots_ready_v1_17,
                            success_slot_detail_v1_17,
                        ) = self._continuous_formation_slots_ready_v1_16(
                            order
                        )

                        if not success_slots_ready_v1_17:
                            # =================================================
                            # OMOKAI_STAGE2K_P1_1_POST_SUCCESS_CONTINUOUS_SLOTS
                            # =================================================
                            #
                            # Leader Nav2 is complete, but formation is NOT.
                            #
                            # Keep the selected leader naturally stationary.
                            # Keep both logical followers under their normal
                            # continuous Stage-2K FormationController.
                            #
                            # Do NOT freeze XY.
                            # Do NOT enter yaw-only.
                            moving_terminal_sync_v1_17 = False

                            self._continuous_formation_publish_preterminal_slot_settle_v1_16(
                                False
                            )

                            self._continuous_formation_publish_moving_terminal_v1_17(
                                False
                            )

                            self._continuous_formation_publish_terminal_yaw_only_v1_12(
                                False
                            )

                            if (
                                leader_success_waiting_slots_since_stage2k
                                <= 0.0
                            ):
                                leader_success_waiting_slots_since_stage2k = now

                            if not leader_success_waiting_slots_logged_v1_17:
                                leader_success_waiting_slots_logged_v1_17 = True

                                self.get_logger().warning(
                                    'OMOKAI STAGE2K LEADER SUCCESS - '
                                    'WAITING FOR LOGICAL FOLLOWER SLOTS | '
                                    f'leader={leader} | '
                                    f'followers={order[1:]} | '
                                    f'slot_state={success_slot_detail_v1_17} | '
                                    'leader=NATURALLY_STOPPED | '
                                    'followers=CONTINUOUS_MOVING_SLOT_TRACKING | '
                                    'terminal_yaw_only=BLOCKED_UNTIL_SLOT_READY'
                                )

                            if (
                                now
                                - leader_success_waiting_slots_since_stage2k
                                >= self.continuous_formation_final_timeout_sec_v7_1
                            ):
                                self._continuous_formation_release_followers_to_nav2_v7_1()

                                self._fail_mission(
                                    'Stage2K follower slot convergence timed out '
                                    'after selected leader Nav2 success; '
                                    + success_slot_detail_v1_17
                                )

                                return

                            time.sleep(
                                self.continuous_formation_control_period_v7_1
                            )

                            continue

                        # Both logical followers are physically in their
                        # maintained slots. Translation may now be frozen
                        # for the final orientation operation.
                        leader_success_waiting_slots_since_stage2k = 0.0

                        frozen_v1_12 = (
                            self._continuous_formation_freeze_followers_v1_12(
                                order
                            )
                        )

                        if frozen_v1_12 is None:
                            self._continuous_formation_release_followers_to_nav2_v7_1()

                            self._fail_mission(
                                'Stage2K could not freeze slot-ready followers '
                                'before terminal yaw'
                            )

                            return

                        terminal_frozen_v1_12 = frozen_v1_12
                        terminal_yaw_only_v1_12 = True

                        self.get_logger().warning(
                            'OMOKAI STAGE2K SLOT-READY TERMINAL HANDOFF | '
                            f'leader={leader} | '
                            f'followers={order[1:]} | '
                            f'slot_state={success_slot_detail_v1_17} | '
                            'translation=COMPLETE | '
                            'terminal_yaw_only=AUTHORIZED'
                        )

                    self._continuous_formation_publish_moving_terminal_v1_17(
                        False
                    )

                    self._continuous_formation_publish_terminal_yaw_only_v1_12(
                        True
                    )

                    break

                pos_error, yaw_error = self._pose_errors(
                    leader_pose,
                    goal.pose,
                )

                if (
                    pos_error <= self.leader_pose_accept_position_m
                    and yaw_error <= self.leader_pose_accept_yaw_rad
                ):
                    break

                self._continuous_formation_release_followers_to_nav2_v7_1()

                self._fail_mission(
                    leader_ticket.error
                    or f'{leader} V7.1 leader action ended with '
                       f'status={leader_ticket.status}'
                )

                return
            pos_error, yaw_error = self._pose_errors(leader_pose, goal.pose)
            if pos_error <= self.leader_pose_accept_position_m and yaw_error <= self.leader_pose_accept_yaw_rad:
                if leader_stable_since is None:
                    leader_stable_since = now
                elif now - leader_stable_since >= self.leader_pose_accept_stable_sec:
                    # V1.12: Robot 1 remains normal NavigateToPose. This broader
                    # coordinator window may not cancel an ACTIVE Nav2 goal.
                    pass
            else:
                leader_stable_since = None
            if now - self.continuous_formation_last_log_wall_v7_1 >= self.continuous_formation_log_interval_sec_v7_1:
                self.continuous_formation_last_log_wall_v7_1 = now
                with self.lock:
                    shape = self.continuous_formation_requested_shape_v7_1
                    owners = {robot_id: self.continuous_formation_last_owner_v7_1.get(robot_id, 'UNKNOWN') for robot_id in order[1:]}
                error_text = ','.join(f'{robot_id}={"N/A" if errors.get(robot_id) is None else f"{errors[robot_id]:.3f}m"}' for robot_id in order[1:])
                self.get_logger().info(f'F2 V7.1 CONTINUOUS TRACKING | shape={shape} | errors={error_text} | leader_speed={leader_percent:.0f}% | owners={owners}')
            time.sleep(self.continuous_formation_control_period_v7_1)

        with self.lock:
            shape = self.continuous_formation_requested_shape_v7_1
            self.continuous_formation_hold_robots_v7_1.clear()
            self.continuous_formation_hold_reason_v7_1 = ''
        self._reset_coupled_speed_limits()
        self._continuous_formation_publish_rejoin_active_v1_13(False)
        self._continuous_formation_publish_preterminal_slot_settle_v1_16(False)
        self._continuous_formation_publish_moving_terminal_v1_17(False)

        # OMOKAI_STAGE2K_P1_1_FINAL_SLOT_INVARIANT
        #
        # No fallback path may freeze follower translation until BOTH
        # logical followers are actually inside their maintained slots.
        if not terminal_yaw_only_v1_12:
            (
                final_slots_ready_stage2k,
                final_slot_detail_stage2k,
            ) = self._continuous_formation_slots_ready_v1_16(
                order
            )

            if not final_slots_ready_stage2k:
                self._continuous_formation_release_followers_to_nav2_v7_1()

                self._fail_mission(
                    'Stage2K refused terminal freeze because logical '
                    'followers are not slot-ready; '
                    + final_slot_detail_stage2k
                )

                return

            frozen_v1_12 = self._continuous_formation_freeze_followers_v1_12(
                order
            )
            if frozen_v1_12 is None:
                self._continuous_formation_release_followers_to_nav2_v7_1()
                self._fail_mission(
                    'V1.12 could not freeze followers before final verification'
                )
                return
            terminal_frozen_v1_12 = frozen_v1_12
            terminal_yaw_only_v1_12 = True

        if terminal_final_leader_pose_v1_12 is None:
            leader_final_v1_12 = self._robot_pose(leader)
            if leader_final_v1_12 is None:
                self._continuous_formation_release_followers_to_nav2_v7_1()
                self._fail_mission(
                    'V1.12 no live Robot-1 final pose for yaw verification'
                )
                return
            terminal_final_leader_pose_v1_12 = (
                self._continuous_formation_copy_pose_v1_12(leader_final_v1_12)
            )

        self._continuous_formation_publish_terminal_yaw_only_v1_12(True)
        self._set_phase(
            'CONTINUOUS_FORMATION_FINALIZING',
            'R1 settled; followers remain at frozen trail positions and finish yaw only',
        )
        final_deadline = time.monotonic() + self.continuous_formation_final_timeout_sec_v7_1
        stable_since: Optional[float] = None
        while True:
            if self.cancel_event.is_set():
                self._continuous_formation_release_followers_to_nav2_v7_1()
                self._cancel_mission('fleet cancel received during V7.1 finalization')
                return
            self._synchronize_holds()
            self._continuous_formation_set_follower_owners_v7_1(order, True)
            self._continuous_formation_publish_terminal_yaw_only_v1_12(True)
            targets, errors = self._continuous_formation_publish_yaw_only_targets_v1_12(
                order,
                terminal_frozen_v1_12,
                terminal_final_leader_pose_v1_12,
                goal,
            )
            missing_reason = self._continuous_formation_pose_missing_failure_v7_1(order)
            if missing_reason:
                self._continuous_formation_release_followers_to_nav2_v7_1()
                self._fail_mission(missing_reason)
                return
            yaw_errors_v1_12: Dict[str, Optional[float]] = {}
            for robot_id_v1_12 in order[1:]:
                actual_v1_12 = self._robot_pose(robot_id_v1_12)
                target_v1_12 = targets.get(robot_id_v1_12)
                if actual_v1_12 is None or target_v1_12 is None:
                    yaw_errors_v1_12[robot_id_v1_12] = None
                    continue
                _, yaw_err_v1_12 = self._pose_errors(
                    actual_v1_12,
                    target_v1_12.pose,
                )
                yaw_errors_v1_12[robot_id_v1_12] = yaw_err_v1_12

            # OMOKAI_F2_HYBRID_V1_17_2_TERMINAL_PIVOT_ALLOWANCE
            #
            # The follower position is frozen before/during the final physical
            # yaw maneuver. A real differential-drive pivot in Gazebo can shift
            # the robot center by a few centimetres even with commanded
            # linear.x == 0.0.
            #
            # Preserve the frozen-position safety invariant, but allow a bounded
            # 3 cm physical pivot margin beyond the original 6 cm verifier.
            #
            # Position must still remain within 9 cm of the frozen physical pose,
            # yaw must still satisfy the existing 0.05 rad limit, and both must
            # remain valid for the existing stable-time requirement.
            frozen_position_tol_v1_12 = 0.09
            yaw_tol_v1_12 = 0.05
            close = all(
                errors.get(robot_id_v1_12) is not None
                and errors[robot_id_v1_12] <= frozen_position_tol_v1_12
                and yaw_errors_v1_12.get(robot_id_v1_12) is not None
                and yaw_errors_v1_12[robot_id_v1_12] <= yaw_tol_v1_12
                for robot_id_v1_12 in order[1:]
            )
            now = time.monotonic()
            if close:
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= self.continuous_formation_final_stable_sec_v7_1:
                    break
            else:
                stable_since = None
            if now >= final_deadline:
                error_text = ','.join(
                    f'{robot_id}={"N/A" if value is None else f"{value:.3f}m"}'
                    for robot_id, value in errors.items()
                )
                yaw_text_v1_12 = ','.join(
                    f'{robot_id}={"N/A" if yaw_errors_v1_12.get(robot_id) is None else f"{yaw_errors_v1_12[robot_id]:.3f}rad"}'
                    for robot_id in order[1:]
                )
                self._continuous_formation_publish_terminal_yaw_only_v1_12(False)
                self._continuous_formation_release_followers_to_nav2_v7_1()
                self._fail_mission(
                    'V1.12 yaw-only finalization timed out; frozen_displacement='
                    + error_text
                    + '; yaw='
                    + yaw_text_v1_12
                )
                return
            time.sleep(self.continuous_formation_control_period_v7_1)
        self.get_logger().warning(
            'F2 HYBRID V1.12 YAW-ONLY FROZEN-TRAIL VERIFIED | '
            + ','.join(
                f'{robot_id}=drift:{errors[robot_id]:.3f}m,yaw:{yaw_errors_v1_12[robot_id]:.3f}rad'
                for robot_id in order[1:]
                if (
                    errors.get(robot_id) is not None
                    and yaw_errors_v1_12.get(robot_id) is not None
                )
            )
        )
        self._complete_continuous_formation_v7_1(leader, shape)

    def _request_column_ownership(self, mission_id: str) -> Tuple[bool, str]:
        if not self.set_mode_client.wait_for_service(
            timeout_sec=self.mode_service_timeout_sec
        ):
            return False, '/omokai/fleet/set_mode is unavailable'

        request = SetFleetMode.Request()
        request.mission_id = mission_id
        request.mode = 'FORMATION'
        request.formation = 'COLUMN'
        request.detail = 'F2 column movement ownership'
        future = self.set_mode_client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _future: done.set())
        if not done.wait(self.mode_service_timeout_sec):
            return False, 'Timed out waiting for fleet ownership response'
        try:
            result = future.result()
        except Exception as exc:  # noqa: BLE001
            return False, f'Fleet ownership request failed: {exc}'
        if result is None or not result.success:
            message = 'Fleet ownership was rejected'
            if result is not None:
                message = str(result.message)
            return False, message
        return True, str(result.message)

    def _mission_worker(self) -> None:
        try:
            self._run_mission()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'F2 mission failed with exception: {exc}')
            self._fail_mission(f'unhandled_exception:{exc}')

    def _run_mission(self) -> None:
        with self.lock:
            leader = self.leader_robot
            order = list(self.ordered_robots)
            goal = self._copy_pose_stamped(self.leader_goal)
            spacing = float(self.spacing_m)

        if self.continuous_formation_v7_1_enabled:
            self._run_continuous_formation_v7_1(
                leader=leader, order=order, goal=goal, spacing=spacing
            )
            return

        if self.shared_master_path_v6_12_enabled:
            self._run_true_shared_master_path_v6_12(
                leader=leader,
                order=order,
                goal=goal,
                spacing=spacing,
            )
            return

        if not self._wait_for_ownership_confirmation(5.0):
            self._fail_mission(
                'fleet ownership was not observed on /omokai/fleet/state'
            )
            return

        initial_poses: Dict[str, Pose] = {}
        for robot_id in order:
            pose = self._robot_pose(robot_id)
            if pose is None:
                self._fail_mission(f'no live pose for {robot_id}')
                return
            initial_poses[robot_id] = pose

        with self.lock:
            self.initial_poses = {
                robot_id: self._copy_pose(pose)
                for robot_id, pose in initial_poses.items()
            }

        if self.trail_convoy_enabled_v6_11:
            self._trail_reset_v6_11(initial_poses[leader])

        # V6.5 keeps the safe side-by-side spawn geometry but removes delayed
        # follower release. In coupled mode both followers receive short rolling
        # acquisition targets immediately after the leader front action is accepted.
        # Their offsets then blend into one common column while the leader path is
        # sampled. Legacy progressive departure remains available as fallback.
        self._record_target(leader, goal)

        if self.trail_convoy_enabled_v6_11:
            release_distance = self.trail_release_distance_m_v6_11
        elif self.coupled_column_enabled:
            release_distance = max(
                self.minimum_departure_release_m,
                spacing * self.departure_release_fraction,
            )
        else:
            release_distance = max(
                self.sequential_min_release_distance_m_v6_6,
                spacing * self.sequential_release_fraction_v6_6,
            )
        if self.trail_convoy_enabled_v6_11:
            self._set_phase(
                'TRAIL_DEPARTING_LEADER',
                (
                    f'{leader} is laying the authoritative Fleet trail; Robot 2 and '
                    f'Robot 3 enter that SAME trail after {release_distance:.2f}m '
                    'clearance and then remain speed-coordinated by trail progress'
                ),
            )
        elif self.coupled_column_enabled:
            self._initialize_coupled_column(order, initial_poses, goal.pose)
            self._set_phase(
                'COUPLED_DEPARTURE',
                (
                    'Leader and all followers are starting one rolling acquisition '
                    f'transaction; desired spacing={spacing:.2f}m and follower '
                    'targets are generated from the leader travelled trajectory'
                ),
            )
        else:
            self._set_phase(
                'DEPARTING_LEADER',
                (
                    f'{leader} is creating departure clearance; followers release '
                    f'sequentially after {release_distance:.2f}m predecessor progress'
                ),
            )

        deadline = time.monotonic() + self.leader_goal_timeout_sec
        if self.trail_convoy_enabled_v6_11:
            spin_ok, spin_reason = self._trail_maybe_spin_initial_goal_v6_11(
                leader, goal, 'leader_final_goal'
            )
            if not spin_ok:
                self._fail_mission(spin_reason)
                return
        else:
            pre_spin_ok, pre_spin_reason = self._execute_pre_spin_v6_10(
                leader,
                goal,
                'leader_final_goal',
                'DEPARTING_LEADER_PRE_SPIN',
            )
            if not pre_spin_ok:
                self._fail_mission(pre_spin_reason)
                return
            if not self.coupled_column_enabled:
                self._set_phase(
                    'DEPARTING_LEADER',
                    (
                        f'{leader} pre-spin complete; creating departure clearance; '
                        f'followers release sequentially after {release_distance:.2f}m '
                        'predecessor progress'
                    ),
                )
        self._record_target(leader, goal)
        leader_ticket = self._send_goal(leader, goal, 'leader_final_goal')
        if not self._wait_for_acceptance(leader_ticket):
            self._fail_mission(
                leader_ticket.error or f'{leader} leader goal was rejected'
            )
            return
        if self.coupled_column_enabled:
            ok, reason = self._dispatch_coupled_followers()
            if not ok:
                self._fail_mission(reason)
                return

        while True:
            leader_pose_accepted = False
            leader_started_wall = time.monotonic()
            leader_best_distance: Optional[float] = None
            leader_last_progress_wall = leader_started_wall
            leader_within_since: Optional[float] = None
            leader_hold_started_wall: Optional[float] = None
            leader_bounded_hold_started_wall: Optional[float] = None
            leader_hold_reason = ''
            leader_hold_clear_since: Optional[float] = None

            while True:
                if leader_ticket.result_event.is_set():
                    if leader_ticket.fleet_pause_requested:
                        resumed, held_duration, resume_reason = (
                            self._wait_for_route_style_ticket_resume(
                                leader_ticket
                            )
                        )
                        if not resumed:
                            self._cancel_mission(
                                resume_reason
                                or 'fleet cancel received during leader resume'
                            )
                            return
                        deadline += held_duration
                        leader_started_wall += held_duration
                        leader_last_progress_wall = time.monotonic()
                        leader_within_since = None
                        leader_hold_started_wall = None
                        leader_bounded_hold_started_wall = None
                        leader_hold_reason = ''
                        leader_hold_clear_since = None
                        self.get_logger().warning(
                            'F2 LEADER ROUTE-STYLE RESUMED | '
                            f'robot={leader} | held={held_duration:.1f}s | '
                            'fresh front action accepted; watchdog reset'
                        )
                        continue
                    break

                if self.cancel_event.is_set():
                    self._cancel_mission('fleet cancel received during movement')
                    return
                now = time.monotonic()
                hold_active, hold_reason, hold_bounded = (
                    self._continuation_hold_state(leader)
                )
                if self.physical_recovery_continuation_enabled and hold_active:
                    leader_hold_clear_since = None
                    if leader_hold_started_wall is None:
                        leader_hold_started_wall = now
                        leader_hold_reason = hold_reason
                        self.get_logger().warning(
                            'F2 PHYSICAL/SAFETY CONTINUATION HOLD | '
                            f'robot={leader} | reason={hold_reason} | '
                            'leader progress and mission timeout clocks are frozen; '
                            'the active stage target remains authoritative.'
                        )
                    if hold_bounded:
                        if leader_bounded_hold_started_wall is None:
                            leader_bounded_hold_started_wall = now
                        elif (
                            now - leader_bounded_hold_started_wall
                            >= self.physical_recovery_continuation_timeout_sec
                        ):
                            self._fail_mission(
                                f'{leader} recovery hold exceeded '
                                f'{self.physical_recovery_continuation_timeout_sec:.1f}s '
                                f'(last_reason={hold_reason})'
                            )
                            return
                    else:
                        # User/F2 pause time is deliberately not charged against
                        # the bounded physical/safety recovery allowance.
                        leader_bounded_hold_started_wall = None
                    self._synchronize_holds()
                    time.sleep(self.control_period)
                    continue

                if leader_hold_started_wall is not None:
                    if leader_hold_clear_since is None:
                        leader_hold_clear_since = now
                    if (
                        now - leader_hold_clear_since
                        < self.physical_recovery_resume_confirmation_sec
                    ):
                        self._synchronize_holds()
                        time.sleep(self.control_period)
                        continue
                    held_duration = now - leader_hold_started_wall
                    deadline += held_duration
                    leader_started_wall += held_duration
                    leader_last_progress_wall = now
                    leader_within_since = None
                    self.get_logger().warning(
                        'F2 PHYSICAL/SAFETY CONTINUATION RESUMED | '
                        f'robot={leader} | held={held_duration:.1f}s | '
                        f'previous_reason={leader_hold_reason} | watchdog reset.'
                    )
                    leader_hold_started_wall = None
                    leader_bounded_hold_started_wall = None
                    leader_hold_reason = ''
                    leader_hold_clear_since = None

                if now >= deadline:
                    self._fail_mission('leader goal timed out')
                    return

                actual = self._robot_pose(leader)
                if self.trail_convoy_enabled_v6_11 and actual is not None:
                    (
                        updated_ticket,
                        path_spin_handled,
                        path_spin_error,
                        path_spin_duration,
                    ) = self._trail_handle_leader_planned_spin_v6_11(
                        leader, leader_ticket, goal
                    )
                    if path_spin_handled:
                        if path_spin_error:
                            self._fail_mission(path_spin_error)
                            return
                        leader_ticket = updated_ticket
                        deadline += path_spin_duration
                        leader_started_wall += path_spin_duration
                        leader_last_progress_wall = time.monotonic()
                        leader_best_distance = None
                        leader_within_since = None
                        continue
                if actual is not None:
                    position_error, yaw_error = self._pose_errors(
                        actual, goal.pose
                    )
                    with self.lock:
                        self.leader_position_error_m = position_error
                        self.leader_yaw_error_rad = yaw_error

                    if leader_best_distance is None:
                        leader_best_distance = position_error
                        leader_last_progress_wall = now
                    elif (
                        position_error
                        <= leader_best_distance - self.leader_progress_improvement_m
                    ):
                        leader_best_distance = position_error
                        leader_last_progress_wall = now

                    within_pose = (
                        position_error <= self.leader_pose_accept_position_m
                        and yaw_error <= self.leader_pose_accept_yaw_rad
                    )
                    if within_pose:
                        if leader_within_since is None:
                            leader_within_since = now
                        elif (
                            now - leader_within_since
                            >= self.leader_pose_accept_stable_sec
                        ):
                            leader_pose_accepted = True
                            leader_ticket.local_timeout_reason = (
                                'leader pose accepted by live TF guard'
                            )
                            self.get_logger().warning(
                                'F2 LEADER POSE-ACCEPTED | '
                                f'robot={leader} | '
                                f'position_error={position_error:.3f}m | '
                                f'yaw_error={yaw_error:.3f}rad | '
                                'canceling the still-active Nav2 action'
                            )
                            self._cancel_ticket_direct(
                                leader_ticket,
                                'leader pose accepted by live TF guard',
                                self.leader_cancel_result_grace_sec,
                            )
                            with self.lock:
                                self.leader_pose_acceptance_used = True
                                self.active_goal_robots.discard(leader)
                            break
                    else:
                        leader_within_since = None

                    if (
                        now - leader_started_wall >= 8.0
                        and now - leader_last_progress_wall
                        >= self.leader_no_progress_timeout_sec
                    ):
                        leader_ticket.local_timeout_reason = (
                            'leader made no material pose progress for '
                            f'{self.leader_no_progress_timeout_sec:.1f}s '
                            f'(position_error={position_error:.3f}m, '
                            f'yaw_error={yaw_error:.3f}rad)'
                        )
                        leader_ticket.error = (
                            f'{leader} {leader_ticket.label} '
                            f'{leader_ticket.local_timeout_reason}'
                        )
                        self.get_logger().warning(
                            'F2 LEADER PROGRESS WATCHDOG | '
                            f'{leader_ticket.error}; canceling for guarded retry'
                        )
                        self._cancel_ticket_direct(
                            leader_ticket,
                            leader_ticket.local_timeout_reason,
                            self.leader_cancel_result_grace_sec,
                        )
                        break

                if self.trail_convoy_enabled_v6_11 and actual is not None:
                    self._trail_record_leader_pose_v6_11(actual)
                self._synchronize_holds()
                if self.coupled_column_enabled and not self.trail_convoy_enabled_v6_11:
                    if actual is not None:
                        self._record_coupled_leader_pose(actual)
                    if not self._movement_is_held():
                        self._update_released_followers(force=False)
                        self._update_coupled_spacing_governor()
                elif not self._movement_is_held():
                    self._release_ready_followers(release_distance)
                    self._update_released_followers(force=False)
                    self._update_sequential_spacing_governor()
                time.sleep(self.control_period)

            if leader_pose_accepted:
                self._clear_leader_retry_hold()
                break

            if (
                leader_ticket.result_event.is_set()
                and leader_ticket.status == GoalStatus.STATUS_SUCCEEDED
            ):
                self._clear_leader_retry_hold()
                break

            retry_ok, retry_reason = self._leader_retry_allowed(
                leader, leader_ticket
            )
            if not retry_ok:
                self._fail_mission(
                    retry_reason
                    or leader_ticket.error
                    or f'leader goal ended with status={leader_ticket.status}'
                )
                return

            with self.lock:
                self.leader_retry_attempt += 1
                retry_number = self.leader_retry_attempt
                self.retry_hold_active = self.leader_retry_hold_followers
                self.retry_hold_robot = leader
                self.retry_hold_reason = (
                    f'Leader retry {retry_number}/{self.leader_abort_retry_count}: '
                    f'{leader_ticket.error or "Nav2 aborted"}'
                )

            self._set_phase(
                'LEADER_RETRY_HOLD',
                (
                    f'{leader} Nav2 goal ended transiently; holding active '
                    f'followers and retrying exact goal '
                    f'{retry_number}/{self.leader_abort_retry_count}'
                ),
            )
            self._synchronize_holds()

            if not self._wait_for_leader_retry_ready(leader):
                self._fail_mission(
                    f'{leader} did not return to a safe retry-ready state'
                )
                return

            if not self._wait_retry_backoff():
                self._cancel_mission('fleet cancel received during leader retry')
                return

            if not self.router_client.wait_for_server(
                timeout_sec=self.router_wait_timeout_sec
            ):
                self._fail_mission(
                    f'Router action unavailable during leader retry: '
                    f'{self.router_action_name}'
                )
                return

            if self.trail_convoy_enabled_v6_11:
                spin_ok, spin_reason = self._trail_maybe_spin_initial_goal_v6_11(
                    leader, goal, f'leader_final_goal_retry_{retry_number}'
                )
                if not spin_ok:
                    self._fail_mission(spin_reason)
                    return
            else:
                pre_spin_ok, pre_spin_reason = self._execute_pre_spin_v6_10(
                    leader,
                    goal,
                    f'leader_final_goal_retry_{retry_number}',
                    'DEPARTING_LEADER_RETRY_PRE_SPIN',
                )
                if not pre_spin_ok:
                    self._fail_mission(pre_spin_reason)
                    return
            self._record_target(leader, goal)
            leader_ticket = self._send_goal(
                leader,
                goal,
                f'leader_final_goal_retry_{retry_number}',
            )
            if not self._wait_for_acceptance(leader_ticket):
                self._fail_mission(
                    leader_ticket.error
                    or f'{leader} retry goal was rejected'
                )
                return

            self._clear_leader_retry_hold()
            self._set_phase(
                'DEPARTING_LEADER_RETRY',
                (
                    f'{leader} retry {retry_number}/'
                    f'{self.leader_abort_retry_count} accepted; '
                    'followers resume after hold-clear confirmation'
                ),
            )

        if not self._wait_for_atomic_phase_unlock():
            self._cancel_mission(
                'fleet cancel received while waiting for atomic resume cohort'
            )
            return

        if self.trail_convoy_enabled_v6_11:
            final_leader_pose = self._robot_pose(leader)
            if final_leader_pose is not None:
                self._trail_record_leader_pose_v6_11(final_leader_pose, force=True)
            if self._run_trail_finalization_v6_11(leader, order, spacing):
                return
            self.get_logger().warning(
                'F2 V6.11 TRAIL FINALIZATION FALLBACK | trail is too short for all '
                'requested lag slots; using the preserved V6.10 staged finalization.'
            )

        live_anchor = self._robot_pose(leader)
        formation_anchor = (
            self._copy_pose(live_anchor)
            if live_anchor is not None
            else self._copy_pose(goal.pose)
        )
        anchor_position_shift, anchor_yaw_shift = self._pose_errors(
            formation_anchor, goal.pose
        )
        with self.lock:
            self.formation_anchor_pose = self._copy_pose(formation_anchor)
            self.formation_anchor_position_shift_m = anchor_position_shift
            self.formation_anchor_yaw_shift_rad = anchor_yaw_shift
        self.get_logger().warning(
            'F2 FORMATION ANCHORED TO SETTLED LEADER | '
            f'robot={leader} | requested_to_anchor_position='
            f'{anchor_position_shift:.3f}m | requested_to_anchor_yaw='
            f'{anchor_yaw_shift:.3f}rad | follower slots will be generated '
            'from the physical leader pose, not the theoretical request'
        )

        # The spacing governor is a cruise-only policy. Finalization uses the
        # proven V6.2/V6.3 staged safety logic at unrestricted Nav2 speed.
        self._reset_coupled_speed_limits()
        final_heading = self._yaw_from_quaternion(formation_anchor.orientation)
        with self.lock:
            self.finalization_handoff_heading = final_heading
            self.finalization_handoff_release_distance = release_distance

        if not self._wait_for_finalization_handoff(
            release_distance, final_heading
        ):
            self._cancel_mission(
                'fleet cancel received during finalization handoff'
            )
            return

        with self.lock:
            self.strict_finalization_stage_active = (
                self.strict_finalization_after_handoff_v6_7
            )
            if self.strict_finalization_stage_active:
                self.finalization_continuation_robots.clear()
        if self.strict_finalization_stage_active:
            self.get_logger().warning(
                'F2 V6.7 STRICT FINALIZATION CHAIN ACTIVE | downstream followers '
                'remain held until their immediate predecessor is confirmed in its '
                'anchored final slot.'
            )

        self._set_phase(
            'FINALIZING',
            (
                'Leader reached destination; follower movement is handed off '
                'safely while exact final-slot stages remain ordered'
            ),
        )
        followers = order[1:]
        for index, robot_id in enumerate(followers, start=1):
            if self.cancel_event.is_set():
                self._cancel_mission('canceled during final column settling')
                return

            final_target_pose = self._slot_from_pose(
                formation_anchor,
                final_heading,
                spacing * index,
            )
            final_target = self._stamped(final_target_pose)

            if not self._wait_for_finalization_resume_barrier(
                robot_id,
                f'activate_finalization_slot_{index}',
            ):
                self._cancel_mission(
                    'fleet cancel received while waiting for finalization resume '
                    f'barrier before {robot_id}'
                )
                return

            if not self._activate_finalization_robot(robot_id, index):
                self._fail_mission(
                    f'{robot_id} could not be released for sequential finalization'
                )
                return

            if self._pose_target_accepted(robot_id, final_target.pose):
                self._record_target(robot_id, final_target)
                self.get_logger().info(
                    f'F2 FINAL SLOT POSE-ACCEPTED | robot={robot_id} | '
                    'already within final tolerance before staged approach'
                )
            else:
                final_slot_completed_without_translation = False
                actual_for_final = self._robot_pose(robot_id)
                final_position_error = math.inf
                final_yaw_error = math.inf
                if actual_for_final is not None:
                    final_position_error, final_yaw_error = self._pose_errors(
                        actual_for_final,
                        final_target.pose,
                    )
                if (
                    actual_for_final is not None
                    and final_position_error <= self.follower_pose_accept_position_m
                    and final_yaw_error > self.follower_pose_accept_yaw_rad
                ):
                    self.get_logger().warning(
                        'F2 V6.7 FINAL POSITION REACHED — HEADING ONLY | '
                        f'robot={robot_id} | position_error={final_position_error:.3f}m | '
                        f'yaw_error={final_yaw_error:.3f}rad | '
                        'pre-slot translation is bypassed'
                    )
                    heading_ok, heading_reason = self._execute_heading_alignment(
                        robot_id,
                        final_heading,
                        f'final_slot_{index}',
                        f'FINALIZING_{robot_id.upper()}_FINAL_HEADING_ALIGN',
                    )
                    if not heading_ok:
                        self._fail_mission(heading_reason)
                        return
                    if self._pose_target_accepted(robot_id, final_target.pose):
                        self._record_target(robot_id, final_target)
                        final_slot_completed_without_translation = True
                        self.get_logger().warning(
                            'F2 V6.7 FINAL SLOT ACCEPTED AFTER HEADING ALIGNMENT | '
                            f'robot={robot_id} | slot={index}'
                        )

                if not final_slot_completed_without_translation:
                    pre_slot, pre_slot_reason = self._build_pre_slot_target(
                        robot_id,
                        final_target.pose,
                        final_heading,
                    )
                    if pre_slot is None:
                        self._fail_mission(pre_slot_reason)
                        return

                    self._set_phase(
                        f'FINALIZING_{robot_id.upper()}_PRE_SLOT',
                        (
                            f'{robot_id} is approaching an aligned pre-slot before '
                            f'final_slot_{index}; safe downstream followers may '
                            'continue while unsafe followers remain held'
                        ),
                    )
                    ok, reason = self._execute_follower_stage(
                        robot_id,
                        pre_slot,
                        f'pre_slot_{index}',
                        self.pre_slot_timeout_sec,
                        adaptive_final_target=final_target.pose,
                        adaptive_final_heading=final_heading,
                    )
                    if not ok:
                        if self.cancel_event.is_set():
                            self._cancel_mission(reason)
                        else:
                            self._fail_mission(reason)
                        return

                    if not self._wait_for_finalization_resume_barrier(
                        robot_id,
                        f'pre_slot_{index}_to_final_slot_{index}',
                    ):
                        self._cancel_mission(
                            'fleet cancel received while waiting for the pre-slot to '
                            f'final-slot resume barrier for {robot_id}'
                        )
                        return

                    self._set_phase(
                        f'FINALIZING_{robot_id.upper()}_FINAL_SLOT',
                        (
                            f'{robot_id} reached its pre-slot and is driving the short '
                            f'aligned segment into final_slot_{index}'
                        ),
                    )
                    ok, reason = self._execute_follower_stage(
                        robot_id,
                        final_target,
                        f'final_slot_{index}',
                        self.final_slot_timeout_sec,
                    )
                    if not ok:
                        if self.cancel_event.is_set():
                            self._cancel_mission(reason)
                        else:
                            self._fail_mission(reason)
                        return

            if not self._wait_for_finalization_resume_barrier(
                robot_id,
                f'completed_final_slot_{index}',
            ):
                self._cancel_mission(
                    'fleet cancel received while waiting for finalization completion '
                    f'barrier after {robot_id}'
                )
                return

            if index < len(followers):
                next_follower = followers[index]
                self._refresh_finalization_continuation_robots(
                    robot_id,
                    log_transition=True,
                )
                with self.lock:
                    next_is_continuing = (
                        next_follower in self.finalization_continuation_robots
                    )
                if next_is_continuing:
                    self.get_logger().warning(
                        'F2 FINALIZATION HANDOFF CONTINUED | '
                        f'completed={robot_id} | next={next_follower} | '
                        'next follower already has safe predecessor clearance; '
                        'the legacy 2.5-second passive hold is skipped.'
                    )
                else:
                    self._set_phase(
                        'FINALIZING_SETTLE',
                        (
                            f'{robot_id} final slot complete; holding the next follower '
                            f'for {self.finalization_settle_sec:.1f}s Nav2 settling time'
                        ),
                    )
                    if not self._wait_finalization_settle():
                        self._cancel_mission(
                            'fleet cancel received during follower finalization settling'
                        )
                        return

        self._clear_finalization_hold()
        self._reset_coupled_speed_limits()
        drain_ok, drain_reason = self._drain_terminal_router_ownership()
        if not drain_ok:
            self._fail_mission(drain_reason)
            return
        with self.lock:
            self.coupled_mode_active = False
            self.mission_terminalized = True
            self.phase = 'SUCCEEDED'
            self.detail = (
                'Leader and all followers reached the requested column pose'
            )
            self.completed_wall = time.monotonic()
            self.active = False
            self.active_goal_robots.clear()
            self.current_tickets.clear()
            self.route_style_paused_tickets.clear()
            self.route_style_pause_failures.clear()
            self.fleet_front_pause_active = False
            self.fleet_front_resume_clear_since_wall = None
            self._reset_coordinated_pause_resume_state_locked()
            self.paused_by_f2.clear()
            self.predictive_acquisition_hold_robots_v6_12_2.clear()
            self.predictive_acquisition_hold_reason_v6_12_2 = ''
            self.continuous_formation_hold_robots_v7_1.clear()
            self.continuous_formation_hold_reason_v7_1 = ''
            self.continuous_formation_hold_candidate_since_v7_1 = None
            self.retry_hold_active = False
            self.retry_hold_reason = ''
            self.retry_hold_robot = ''
            self.finalization_hold_active = False
            self.finalization_active_robot = ''
            self.finalization_hold_reason = ''
            self.finalization_stage = ''
            self.finalization_continuation_robots.clear()
            self.finalization_handoff_heading = None
            self.finalization_handoff_release_distance = 0.0
            self.finalization_handoff_ready = False
            self.strict_finalization_stage_active = False
        self.get_logger().info(
            f'F2 COLUMN SUCCEEDED | mission={self.mission_id} | leader={leader}'
        )
        self._release_fleet_ownership()
        self._publish_status()

    def _release_ready_followers(self, release_distance: float) -> None:
        if self.trail_convoy_enabled_v6_11:
            self._release_ready_trail_followers_v6_11(release_distance)
            return
        if self.coupled_column_enabled:
            return
        with self.lock:
            order = list(self.ordered_robots)
            released = set(self.released_followers)

        for index in range(1, len(order)):
            follower_id = order[index]
            if follower_id in released:
                continue

            # Followers are released strictly in order. robot_3 cannot start
            # converging until robot_2 has itself departed, preventing the two
            # side-by-side robots from crossing through one another.
            if index > 1 and order[index - 1] not in released:
                break

            predecessor_id = order[index - 1]
            predecessor = self._robot_pose(predecessor_id)
            with self.lock:
                predecessor_initial = self.initial_poses.get(predecessor_id)
            if predecessor is None or predecessor_initial is None:
                break

            progress = self._distance(predecessor, predecessor_initial)
            if progress < release_distance:
                break

            heading = self._predecessor_heading(
                follower_id, predecessor
            )
            target = self._stamped(
                self._slot_from_pose(predecessor, heading, self.spacing_m)
            )
            spin_required, _, _, _, _ = self._pre_spin_decision_v6_10(
                follower_id, target
            )
            if spin_required:
                self._pace_upstream_for_pre_spin_v6_10(follower_id)
            pre_spin_ok, pre_spin_reason = self._execute_pre_spin_v6_10(
                follower_id,
                target,
                f'depart_follow_{predecessor_id}',
                f'DEPARTING_{follower_id.upper()}_PRE_SPIN',
            )
            if not pre_spin_ok:
                raise RuntimeError(pre_spin_reason)
            # The predecessor may have moved while the follower aligned. Rebuild the
            # translation slot from the latest live predecessor pose so pre-spin
            # does not create an already-stale departure target.
            predecessor_after_spin = self._robot_pose(predecessor_id)
            if predecessor_after_spin is not None:
                heading = self._predecessor_heading(
                    follower_id, predecessor_after_spin
                )
                target = self._stamped(
                    self._slot_from_pose(
                        predecessor_after_spin, heading, self.spacing_m
                    )
                )
            self._record_target(follower_id, target)
            ticket = self._send_goal(
                follower_id, target, f'depart_follow_{predecessor_id}'
            )
            if not self._wait_for_acceptance(ticket):
                raise RuntimeError(
                    ticket.error
                    or f'{follower_id} departure goal was rejected'
                )
            with self.lock:
                self.released_followers.add(follower_id)
                released.add(follower_id)
                self.phase = f'DEPARTING_{follower_id.upper()}'
                self.detail = (
                    f'{follower_id} released behind {predecessor_id}; '
                    'remaining followers stay held until clearance exists'
                )
            self._publish_status()

    # ------------------------------------------------------------------
    # V6.11 LEADER-TRAIL / BREADCRUMB CONVOY
    # ------------------------------------------------------------------
    # ============================================================
    # F2 V6.12 TRUE SHARED MASTER PATH
    # ============================================================
    def _v6_12_wait_future(self, future, timeout_sec: float) -> bool:
        done = threading.Event()
        future.add_done_callback(lambda _future: done.set())
        return done.wait(max(0.1, float(timeout_sec)))

    def _v6_12_compute_master_path(
        self,
        leader: str,
        leader_pose: Pose,
        goal: PoseStamped,
        spacing: float,
        robot_count: int,
    ) -> Tuple[Optional[NavPath], str]:
        client = self.shared_compute_path_clients_v6_12.get(leader)
        if client is None:
            return None, f'no ComputePathToPose client for leader {leader}'
        server_wait_started = time.monotonic()
        if not client.wait_for_server(timeout_sec=self.router_wait_timeout_sec):
            return None, f'{leader} ComputePathToPose action unavailable'
        server_wait_elapsed = time.monotonic() - server_wait_started

        request = ComputePathToPose.Goal()
        request.goal = self._copy_pose_stamped(goal)
        request.start = self._stamped(leader_pose)
        request.planner_id = self.shared_master_planner_id_v6_12 or 'GridBased'
        request.use_start = True
        request_started = time.monotonic()
        self.get_logger().warning(
            'F2 V6.12.2 MASTER PATH PLAN REQUEST | '
            f'leader={leader} | planner_id={request.planner_id} | '
            f'server_wait={server_wait_elapsed:.3f}s | '
            f'timeout={self.shared_master_plan_timeout_sec_v6_12:.1f}s'
        )
        future = client.send_goal_async(request)
        if not self._v6_12_wait_future(
            future, self.shared_master_plan_timeout_sec_v6_12
        ):
            return None, 'timed out waiting for shared master planner acceptance'
        acceptance_elapsed = time.monotonic() - request_started
        try:
            handle = future.result()
        except Exception as exc:  # noqa: BLE001
            return None, f'shared master planner send failed: {exc}'
        if handle is None or not handle.accepted:
            return None, f'{leader} shared master planner rejected the request'
        self.get_logger().warning(
            'F2 V6.12.2 MASTER PATH PLAN ACCEPTED | '
            f'leader={leader} | elapsed={acceptance_elapsed:.3f}s'
        )

        result_future = handle.get_result_async()
        result_started = time.monotonic()
        if not self._v6_12_wait_future(
            result_future, self.shared_master_plan_timeout_sec_v6_12
        ):
            try:
                handle.cancel_goal_async()
            except Exception:
                pass
            return None, 'timed out waiting for shared master planner result'
        try:
            wrapped = result_future.result()
        except Exception as exc:  # noqa: BLE001
            return None, f'shared master planner result failed: {exc}'
        if wrapped is None or int(wrapped.status) != GoalStatus.STATUS_SUCCEEDED:
            status = GoalStatus.STATUS_UNKNOWN if wrapped is None else int(wrapped.status)
            return None, f'shared master planner ended with status={status}'
        result_wait_elapsed = time.monotonic() - result_started
        total_elapsed = time.monotonic() - request_started
        path = copy.deepcopy(wrapped.result.path)
        if len(path.poses) < 2:
            return None, 'shared master planner returned fewer than two poses'
        planning_time_sec = None
        planning_time = getattr(wrapped.result, 'planning_time', None)
        if planning_time is not None:
            try:
                planning_time_sec = (
                    float(planning_time.sec)
                    + float(planning_time.nanosec) * 1e-9
                )
            except Exception:
                planning_time_sec = None
        planning_text = (
            'unknown' if planning_time_sec is None else f'{planning_time_sec:.3f}s'
        )
        self.get_logger().warning(
            'F2 V6.12.2 MASTER PATH PLAN RESULT | '
            f'leader={leader} | total_wall={total_elapsed:.3f}s | '
            f'result_wait={result_wait_elapsed:.3f}s | '
            f'nav2_planning_time={planning_text} | poses={len(path.poses)}'
        )

        # Freeze the exact planner path itself. V6.12.2 deliberately keeps the
        # exact Nav2 geometry. Followers join at predicted future stations on
        # this path instead of being forced back to P0.
        frozen = copy.deepcopy(path)
        frozen.header.frame_id = str(frozen.header.frame_id or self.global_frame)
        with self.lock:
            self.shared_master_path_v6_12 = copy.deepcopy(frozen)
            self.shared_master_arc_v6_12 = self._v6_12_arc_table(frozen)
            self.shared_master_length_v6_12 = (
                self.shared_master_arc_v6_12[-1][0]
                if self.shared_master_arc_v6_12 else 0.0
            )
            self.shared_leader_start_s_v6_12 = 0.0
            self.shared_final_s_v6_12.clear()
            self.shared_command_end_s_v6_12.clear()
            self.shared_corner_events_v6_12 = self._v6_12_find_corner_events_locked()
            for robot_id in self.robot_ids:
                self.shared_corner_done_v6_12[robot_id].clear()
                self.shared_path_retry_count_by_robot_v6_12[robot_id] = 0
        self.get_logger().warning(
            'F2 V6.12 MASTER PATH FROZEN | '
            f'leader={leader} | planner_poses={len(frozen.poses)} | '
            'artificial_extension=NONE | path_entry_s=0.00m | '
            f'length={self.shared_master_length_v6_12:.2f}m | '
            f'corners={len(self.shared_corner_events_v6_12)} | '
            'generation=1; Robot 1/2/3 will consume this EXACT SAME geometry'
        )
        return frozen, ''

    def _v6_12_extend_master_path_backward(
        self,
        path: NavPath,
        spacing: float,
        robot_count: int,
    ) -> Tuple[Optional[NavPath], float]:
        if len(path.poses) < 2:
            return None, 0.0
        start = path.poses[0]
        sx = float(start.pose.position.x)
        sy = float(start.pose.position.y)
        heading = None
        for candidate in path.poses[1:]:
            dx = float(candidate.pose.position.x) - sx
            dy = float(candidate.pose.position.y) - sy
            if math.hypot(dx, dy) >= 0.08:
                heading = math.atan2(dy, dx)
                break
        if heading is None:
            heading = self._yaw_from_quaternion(start.pose.orientation)

        back_extent = max(
            0.0,
            float(spacing) * max(0, int(robot_count) - 1)
            + self.shared_backward_extension_extra_m_v6_12,
        )
        sample = self.shared_master_sample_m_v6_12
        extended = NavPath()
        extended.header.frame_id = self.global_frame
        extended.header.stamp = self.get_clock().now().to_msg()
        count = max(1, int(math.ceil(back_extent / sample)))
        actual_back = count * sample
        for index in range(count, 0, -1):
            distance = index * sample
            pose = PoseStamped()
            pose.header.frame_id = self.global_frame
            pose.header.stamp = extended.header.stamp
            pose.pose.position.x = sx - distance * math.cos(heading)
            pose.pose.position.y = sy - distance * math.sin(heading)
            pose.pose.position.z = float(start.pose.position.z)
            pose.pose.orientation = self._quaternion_from_yaw(heading)
            extended.poses.append(pose)
        for source in path.poses:
            pose = self._copy_pose_stamped(source)
            pose.header.frame_id = self.global_frame
            pose.header.stamp = extended.header.stamp
            extended.poses.append(pose)
        return extended, actual_back

    def _v6_12_arc_table(self, path: NavPath) -> List[Tuple[float, PoseStamped]]:
        table: List[Tuple[float, PoseStamped]] = []
        cumulative = 0.0
        previous: Optional[PoseStamped] = None
        for source in path.poses:
            pose = self._copy_pose_stamped(source)
            if previous is not None:
                cumulative += math.hypot(
                    float(pose.pose.position.x) - float(previous.pose.position.x),
                    float(pose.pose.position.y) - float(previous.pose.position.y),
                )
            table.append((cumulative, pose))
            previous = pose
        return table

    def _v6_12_pose_at_s(self, requested_s: float) -> Optional[PoseStamped]:
        with self.lock:
            table = [
                (s, self._copy_pose_stamped(pose))
                for s, pose in self.shared_master_arc_v6_12
            ]
        if not table:
            return None
        target = min(table[-1][0], max(table[0][0], float(requested_s)))
        if target <= table[0][0]:
            return table[0][1]
        for index in range(1, len(table)):
            s1, p1 = table[index]
            s0, p0 = table[index - 1]
            if target > s1:
                continue
            span = max(1e-9, s1 - s0)
            ratio = min(1.0, max(0.0, (target - s0) / span))
            result = PoseStamped()
            result.header.frame_id = self.global_frame
            result.header.stamp = self.get_clock().now().to_msg()
            result.pose.position.x = (
                float(p0.pose.position.x)
                + ratio * (float(p1.pose.position.x) - float(p0.pose.position.x))
            )
            result.pose.position.y = (
                float(p0.pose.position.y)
                + ratio * (float(p1.pose.position.y) - float(p0.pose.position.y))
            )
            result.pose.position.z = (
                float(p0.pose.position.z)
                + ratio * (float(p1.pose.position.z) - float(p0.pose.position.z))
            )
            heading = math.atan2(
                float(p1.pose.position.y) - float(p0.pose.position.y),
                float(p1.pose.position.x) - float(p0.pose.position.x),
            )
            result.pose.orientation = self._quaternion_from_yaw(heading)
            return result
        return table[-1][1]

    def _v6_12_project_pose(self, pose: Pose) -> Tuple[float, float]:
        with self.lock:
            table = [
                (s, self._copy_pose_stamped(item))
                for s, item in self.shared_master_arc_v6_12
            ]
        if len(table) < 2:
            return 0.0, float('inf')
        px = float(pose.position.x)
        py = float(pose.position.y)
        best_s = table[0][0]
        best_distance = float('inf')
        for index in range(1, len(table)):
            s0, a = table[index - 1]
            s1, b = table[index]
            ax = float(a.pose.position.x)
            ay = float(a.pose.position.y)
            bx = float(b.pose.position.x)
            by = float(b.pose.position.y)
            dx = bx - ax
            dy = by - ay
            length_sq = dx * dx + dy * dy
            if length_sq <= 1e-12:
                continue
            ratio = ((px - ax) * dx + (py - ay) * dy) / length_sq
            ratio = min(1.0, max(0.0, ratio))
            qx = ax + ratio * dx
            qy = ay + ratio * dy
            distance = math.hypot(px - qx, py - qy)
            if distance < best_distance:
                best_distance = distance
                best_s = s0 + ratio * (s1 - s0)
        return best_s, best_distance

    def _v6_12_path_slice(self, start_s: float, end_s: float) -> Optional[NavPath]:
        with self.lock:
            table = [
                (s, self._copy_pose_stamped(item))
                for s, item in self.shared_master_arc_v6_12
            ]
        if len(table) < 2:
            return None
        low = max(table[0][0], min(float(start_s), float(end_s)))
        high = min(table[-1][0], max(float(start_s), float(end_s)))
        if high - low < 0.04:
            return None
        result = NavPath()
        result.header.frame_id = self.global_frame
        result.header.stamp = self.get_clock().now().to_msg()
        first = self._v6_12_pose_at_s(low)
        last = self._v6_12_pose_at_s(high)
        if first is None or last is None:
            return None
        first.header = copy.deepcopy(result.header)
        result.poses.append(first)
        for s_value, pose in table:
            if s_value <= low + 1e-6 or s_value >= high - 1e-6:
                continue
            pose.header = copy.deepcopy(result.header)
            result.poses.append(pose)
        last.header = copy.deepcopy(result.header)
        result.poses.append(last)
        return result

    def _v6_12_remaining_path_for_robot(self, robot_id: str) -> Optional[NavPath]:
        pose = self._robot_pose(robot_id)
        if pose is None:
            return None
        current_s, lateral = self._v6_12_project_pose(pose)
        with self.lock:
            command_end = self.shared_command_end_s_v6_12.get(robot_id)
        if command_end is None:
            return None
        if lateral > 0.55:
            self.get_logger().warning(
                'F2 V6.12 RESUME PATH LATERAL OFFSET | '
                f'robot={robot_id} | lateral={lateral:.2f}m; remaining shared path '
                'will start at the nearest master-path projection'
            )
        return self._v6_12_path_slice(current_s, command_end)

    def _v6_12_path_heading_at_s(self, requested_s: float) -> Optional[float]:
        before = self._v6_12_pose_at_s(requested_s - 0.05)
        after = self._v6_12_pose_at_s(requested_s + 0.05)
        if before is None or after is None:
            return None
        dx = float(after.pose.position.x) - float(before.pose.position.x)
        dy = float(after.pose.position.y) - float(before.pose.position.y)
        if math.hypot(dx, dy) < 1e-4:
            return self._yaw_from_quaternion(after.pose.orientation)
        return math.atan2(dy, dx)

    def _v6_12_find_corner_events_locked(self) -> List[Tuple[float, float, float, int]]:
        table = self.shared_master_arc_v6_12
        if len(table) < 3:
            return []
        window = self.shared_corner_window_m_v6_12
        events: List[Tuple[float, float, float, int]] = []
        last_s = -999.0
        for s_value, _pose in table:
            if s_value < self.shared_leader_start_s_v6_12 + 0.15:
                continue
            if s_value > table[-1][0] - 0.15:
                continue
            before = self._v6_12_path_heading_at_s(s_value - window)
            after = self._v6_12_path_heading_at_s(s_value + window)
            if before is None or after is None:
                continue
            turn = abs(self._angle_difference(after, before))
            if turn < self.shared_corner_turn_rad_v6_12:
                continue
            if s_value - last_s < max(0.25, 2.0 * window):
                continue
            key = len(events) + 1
            events.append((s_value, after, turn, key))
            last_s = s_value
        return events

    def _v6_12_stage_robot(
        self,
        robot_id: str,
        target_s: float,
        stage_index: int,
    ) -> Tuple[bool, str]:
        target = self._v6_12_pose_at_s(target_s)
        if target is None:
            return False, f'no V6.12 staging pose for {robot_id}'
        self._record_target(robot_id, target)
        attempts = self.shared_stage_corrections_v6_12 + 1
        for attempt in range(attempts):
            self._set_phase(
                f'MASTER_PATH_STAGING_{robot_id.upper()}',
                f'{robot_id} acquiring shared master-path initial slot at s={target_s:.2f}m; '
                'leader remains stationary until all followers are on the same line',
            )
            ticket = self._send_goal(
                robot_id,
                target,
                f'v6_12_master_path_stage_{stage_index}_{attempt + 1}',
            )
            ok, reason = self._wait_for_ticket(
                ticket,
                self.pre_slot_timeout_sec,
                monitor_progress=True,
            )
            if not ok:
                return False, reason
            actual = self._robot_pose(robot_id)
            if actual is None:
                return False, f'no live pose after staging {robot_id}'
            pos_err, yaw_err = self._pose_errors(actual, target.pose)
            if (
                pos_err <= self.shared_stage_position_accept_m_v6_12
                and yaw_err <= self.shared_stage_yaw_accept_rad_v6_12
            ):
                self.get_logger().warning(
                    'F2 V6.12 MASTER PATH SLOT ACQUIRED | '
                    f'robot={robot_id} | s={target_s:.2f}m | '
                    f'position_error={pos_err:.3f}m | yaw_error={yaw_err:.3f}rad'
                )
                return True, ''
            self.get_logger().warning(
                'F2 V6.12 STAGING CORRECTION | '
                f'robot={robot_id} | attempt={attempt + 1}/{attempts} | '
                f'position_error={pos_err:.3f}m | yaw_error={yaw_err:.3f}rad'
            )
        return False, f'{robot_id} could not acquire the shared master-path staging slot'

    def _v6_12_2_heading_error_to_path(self, pose: Pose, s_value: float) -> float:
        heading = self._v6_12_path_heading_at_s(s_value + 0.05)
        if heading is None:
            return 0.0
        return abs(self._angle_difference(
            heading, self._yaw_from_quaternion(pose.orientation)
        ))

    def _v6_12_2_merge_eta(
        self,
        robot_pose: Pose,
        target_s: float,
        speed_mps: Optional[float] = None,
    ) -> float:
        target = self._v6_12_pose_at_s(target_s)
        if target is None:
            return self.predictive_horizon_sec_v6_12_2
        dx = float(target.pose.position.x) - float(robot_pose.position.x)
        dy = float(target.pose.position.y) - float(robot_pose.position.y)
        distance = math.hypot(dx, dy)
        current_yaw = self._yaw_from_quaternion(robot_pose.orientation)
        if distance > 0.03:
            bearing = math.atan2(dy, dx)
            turn = abs(self._angle_difference(bearing, current_yaw))
        else:
            turn = self._v6_12_2_heading_error_to_path(robot_pose, target_s)
        travel_speed = (
            self.predictive_nominal_follower_speed_mps_v6_12_2
            if speed_mps is None
            else max(self.predictive_min_eta_speed_mps_v6_12_2, float(speed_mps))
        )
        eta = (
            distance / max(self.predictive_min_eta_speed_mps_v6_12_2, travel_speed)
            + turn / self.predictive_turn_rate_radps_v6_12_2
            + self.predictive_eta_settle_sec_v6_12_2
        )
        return min(self.predictive_horizon_sec_v6_12_2, max(0.0, eta))

    def _v6_12_2_predict_merge_station(
        self,
        follower_pose: Pose,
        predecessor_s: float,
        predecessor_speed_mps: float,
        spacing: float,
        follower_end_s: float,
    ) -> Tuple[float, float]:
        speed = min(
            self.predictive_max_path_speed_mps_v6_12_2,
            max(0.0, float(predecessor_speed_mps)),
        )
        candidate = max(0.0, predecessor_s - spacing)
        eta = self._v6_12_2_merge_eta(follower_pose, candidate)
        for _ in range(5):
            future_predecessor_s = predecessor_s + speed * eta
            candidate = max(0.0, future_predecessor_s - spacing)
            candidate = min(
                max(0.0, follower_end_s - 0.05),
                candidate,
            )
            eta = self._v6_12_2_merge_eta(follower_pose, candidate)
        return candidate, eta

    def _v6_12_2_upstream_ceiling(self, predicted_gap: float, spacing: float) -> float:
        soft = spacing + self.predictive_soft_gap_extra_m_v6_12_2
        hard = spacing + self.predictive_hard_gap_extra_m_v6_12_2
        floor = self.predictive_min_rolling_percent_v6_12_2
        if predicted_gap <= soft:
            return 100.0
        if predicted_gap >= hard:
            return floor
        fraction = (predicted_gap - soft) / max(1e-6, hard - soft)
        # Smoothstep avoids visible slope changes at the edges of the catch-up band.
        blend = fraction * fraction * (3.0 - 2.0 * fraction)
        return 100.0 - (100.0 - floor) * blend

    def _v6_12_2_navigation_token(self, robot_id: str) -> str:
        with self.lock:
            view = self.robots.get(robot_id)
            return (
                self._navigation_state_token(view.navigation_state)
                if view is not None else 'UNKNOWN'
            )

    def _v6_12_2_true_hold_upstream(
        self,
        upstream: List[str],
        follower: str,
        reason: str,
    ) -> Tuple[bool, str]:
        with self.lock:
            self.predictive_acquisition_hold_robots_v6_12_2.update(upstream)
            self.predictive_acquisition_hold_reason_v6_12_2 = reason
        self.get_logger().warning(
            'F2 V6.12.2 PREDICTIVE TRUE HOLD REQUESTED | '
            f'joining={follower} | upstream={upstream} | reason={reason} | '
            'same FollowPath front actions remain preserved'
        )
        deadline = time.monotonic() + self.predictive_pause_confirm_timeout_sec_v6_12_2
        last_log = 0.0
        while time.monotonic() < deadline:
            if self.cancel_event.is_set():
                return False, 'cancel while waiting for predictive true hold'
            self._synchronize_holds()
            states = {rid: self._v6_12_2_navigation_token(rid) for rid in upstream}
            if all(state == 'PAUSED' for state in states.values()):
                self.get_logger().warning(
                    'F2 V6.12.2 PREDICTIVE TRUE HOLD CONFIRMED | '
                    f'joining={follower} | upstream={upstream} | states={states}'
                )
                return True, ''
            now = time.monotonic()
            if now - last_log >= 1.0:
                last_log = now
                self.get_logger().warning(
                    'F2 V6.12.2 PREDICTIVE TRUE HOLD WAIT | '
                    f'joining={follower} | states={states}'
                )
            time.sleep(self.control_period)
        return False, f'predictive true hold did not reach PAUSED for {upstream}'

    def _v6_12_2_resume_upstream_hold(
        self,
        upstream: List[str],
        follower: str,
    ) -> Tuple[bool, str]:
        with self.lock:
            self.predictive_acquisition_hold_robots_v6_12_2.difference_update(upstream)
            if not self.predictive_acquisition_hold_robots_v6_12_2:
                self.predictive_acquisition_hold_reason_v6_12_2 = ''
        self.get_logger().warning(
            'F2 V6.12.2 PREDICTIVE TRUE HOLD RELEASE ARMED | '
            f'joining={follower} | upstream={upstream} | '
            'generic internal-hold release will resume the preserved FollowPath backends'
        )
        deadline = time.monotonic() + self.predictive_resume_confirm_timeout_sec_v6_12_2
        stable_since = None
        while time.monotonic() < deadline:
            if self.cancel_event.is_set():
                return False, 'cancel while releasing predictive true hold'
            self._synchronize_holds()
            with self.lock:
                user_paused = self.fleet_paused or self.fleet_mode == 'PAUSED'
            if user_paused:
                # Never auto-release an acquisition hold through a user Fleet pause.
                stable_since = None
                time.sleep(self.control_period)
                continue
            states = {rid: self._v6_12_2_navigation_token(rid) for rid in upstream}
            ready = all(
                state in {'NAVIGATING', 'SENDING', 'RESUMING'}
                for state in states.values()
            )
            now = time.monotonic()
            if ready:
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= 0.35:
                    self.get_logger().warning(
                        'F2 V6.12.2 PREDICTIVE TRUE HOLD RELEASED | '
                        f'joining={follower} | upstream={upstream} | states={states}'
                    )
                    return True, ''
            else:
                stable_since = None
            time.sleep(self.control_period)
        return False, f'predictive true hold resume not confirmed for {upstream}'

    def _v6_12_2_predictive_stage_robot(
        self,
        robot_id: str,
        predecessor: str,
        upstream: List[str],
        spacing: float,
        stage_index: int,
        predecessor_speed_seed: float,
    ) -> Tuple[bool, str, float, List[str]]:
        follower_pose = self._robot_pose(robot_id)
        predecessor_pose = self._robot_pose(predecessor)
        if follower_pose is None or predecessor_pose is None:
            return False, 'missing live pose for predictive merge', 0.0, []
        predecessor_s, _ = self._v6_12_project_pose(predecessor_pose)
        follower_end_s = self.shared_command_end_s_v6_12.get(
            robot_id, self.shared_master_length_v6_12
        )
        target_s, initial_eta = self._v6_12_2_predict_merge_station(
            follower_pose,
            predecessor_s,
            predecessor_speed_seed,
            spacing,
            follower_end_s,
        )
        target = self._v6_12_pose_at_s(target_s)
        if target is None:
            return False, f'no predictive merge pose for {robot_id}', 0.0, []
        self._record_target(robot_id, target)
        self._set_phase(
            f'PREDICTIVE_MERGE_{robot_id.upper()}',
            f'{robot_id} rolling toward frozen intercept s={target_s:.2f}m behind '
            f'{predecessor}; ETA={initial_eta:.2f}s; upstream speed will be shaped smoothly',
        )
        self.get_logger().warning(
            'F2 V6.12.2 PREDICTIVE MERGE COMMITTED | '
            f'robot={robot_id} | predecessor={predecessor} | target_s={target_s:.2f}m | '
            f'initial_eta={initial_eta:.2f}s | upstream={upstream} | P0_REQUIRED=FALSE'
        )
        ticket = self._send_goal(
            robot_id,
            target,
            f'v6_12_2_predictive_merge_{stage_index}',
        )
        if not self._wait_for_acceptance(ticket):
            return False, ticket.error or 'predictive merge goal rejected', 0.0, []

        deadline = time.monotonic() + self.pre_slot_timeout_sec
        previous_loop_wall = time.monotonic()
        previous_pred_s = predecessor_s
        previous_pred_wall = previous_loop_wall
        pred_speed = min(
            self.predictive_max_path_speed_mps_v6_12_2,
            max(0.0, predecessor_speed_seed),
        )
        previous_follower_xy = (
            float(follower_pose.position.x), float(follower_pose.position.y)
        )
        previous_follower_wall = previous_pred_wall
        follower_speed = self.predictive_nominal_follower_speed_mps_v6_12_2
        hard_bad_since = None
        held_upstream: List[str] = []
        last_log = 0.0

        while not ticket.result_event.is_set():
            if self.cancel_event.is_set():
                return False, 'cancel during predictive merge', 0.0, held_upstream
            if time.monotonic() >= deadline:
                return False, f'{robot_id} predictive merge timed out', 0.0, held_upstream
            self._synchronize_holds()
            loop_now = time.monotonic()
            loop_dt = max(0.0, loop_now - previous_loop_wall)
            previous_loop_wall = loop_now
            movement_held = self._movement_is_held()
            if movement_held:
                # User Fleet pause, recovery/safety holds and the rare upstream
                # true hold must not consume the follower acquisition watchdog.
                deadline += loop_dt
            if movement_held and not held_upstream:
                # Do not interpret an intentional external pause/recovery as a
                # catch-up failure and accidentally escalate it into a true hold.
                time.sleep(self.control_period)
                continue
            follower_pose = self._robot_pose(robot_id)
            predecessor_pose = self._robot_pose(predecessor)
            if follower_pose is None or predecessor_pose is None:
                time.sleep(self.control_period)
                continue
            now = time.monotonic()
            pred_s, _pred_lat = self._v6_12_project_pose(predecessor_pose)
            dt_pred = max(1e-3, now - previous_pred_wall)
            instant_pred_speed = max(0.0, (pred_s - previous_pred_s) / dt_pred)
            instant_pred_speed = min(
                self.predictive_max_path_speed_mps_v6_12_2,
                instant_pred_speed,
            )
            pred_speed = 0.70 * pred_speed + 0.30 * instant_pred_speed
            previous_pred_s = pred_s
            previous_pred_wall = now

            fx = float(follower_pose.position.x)
            fy = float(follower_pose.position.y)
            dt_follower = max(1e-3, now - previous_follower_wall)
            instant_follower_speed = math.hypot(
                fx - previous_follower_xy[0], fy - previous_follower_xy[1]
            ) / dt_follower
            if instant_follower_speed > 0.01:
                follower_speed = 0.75 * follower_speed + 0.25 * min(
                    0.60, instant_follower_speed
                )
            previous_follower_xy = (fx, fy)
            previous_follower_wall = now

            eta_now = self._v6_12_2_merge_eta(
                follower_pose,
                target_s,
                max(self.predictive_min_eta_speed_mps_v6_12_2, follower_speed),
            )
            predicted_gap = pred_s + pred_speed * eta_now - target_s
            ceiling = self._v6_12_2_upstream_ceiling(predicted_gap, spacing)

            if not held_upstream:
                if len(upstream) > 1:
                    self._v6_12_update_spacing_governor(
                        upstream,
                        spacing,
                        speed_ceiling_percent=ceiling,
                        smooth_only=True,
                        slew_percent_per_sec=(
                            self.predictive_upstream_slew_percent_per_sec_v6_12_2
                        ),
                    )
                else:
                    self._v6_12_publish_speed_limits(
                        {upstream[0]: ceiling},
                        slew_percent_per_sec=(
                            self.predictive_upstream_slew_percent_per_sec_v6_12_2
                        ),
                    )

                hard_bad = (
                    ceiling <= self.predictive_min_rolling_percent_v6_12_2 + 1.0
                    and predicted_gap >= (
                        spacing + self.predictive_hard_gap_extra_m_v6_12_2
                    )
                    and (pred_s - target_s) >= (
                        spacing + self.predictive_true_hold_safe_extra_m_v6_12_2
                    )
                )
                if hard_bad:
                    if hard_bad_since is None:
                        hard_bad_since = now
                    elif (
                        now - hard_bad_since
                        >= self.predictive_true_hold_confirm_sec_v6_12_2
                    ):
                        ok, reason = self._v6_12_2_true_hold_upstream(
                            upstream,
                            robot_id,
                            'rolling catch-up remained infeasible at minimum smooth pace',
                        )
                        if not ok:
                            return False, reason, 0.0, []
                        held_upstream = list(upstream)
                        hard_bad_since = None
                else:
                    hard_bad_since = None

            if now - last_log >= self.predictive_merge_log_interval_sec_v6_12_2:
                last_log = now
                self.get_logger().info(
                    'F2 V6.12.2 PREDICTIVE MERGE TRACKING | '
                    f'robot={robot_id} | predecessor={predecessor} | '
                    f'target_s={target_s:.2f}m | predecessor_s={pred_s:.2f}m | '
                    f'pred_speed={pred_speed:.2f}m/s | follower_speed={follower_speed:.2f}m/s | '
                    f'eta={eta_now:.2f}s | predicted_gap={predicted_gap:.2f}m | '
                    f'upstream_ceiling={ceiling:.0f}% | true_hold={bool(held_upstream)}'
                )
            time.sleep(self.control_period)

        if ticket.status != GoalStatus.STATUS_SUCCEEDED:
            return False, ticket.error or (
                f'{robot_id} predictive merge ended with status={ticket.status}'
            ), 0.0, held_upstream

        actual = self._robot_pose(robot_id)
        predecessor_pose = self._robot_pose(predecessor)
        if actual is None or predecessor_pose is None:
            return False, 'missing live pose after predictive merge', 0.0, held_upstream
        follower_s, follower_lat = self._v6_12_project_pose(actual)
        predecessor_s, _ = self._v6_12_project_pose(predecessor_pose)
        gap = predecessor_s - follower_s
        heading_error = self._v6_12_2_heading_error_to_path(actual, follower_s)
        accepted = (
            follower_lat <= self.predictive_path_lateral_accept_m_v6_12_2
            and heading_error <= self.predictive_path_heading_accept_rad_v6_12_2
            and gap >= self.predictive_min_gap_m_v6_12_2
            and gap <= spacing + self.predictive_gap_accept_extra_m_v6_12_2
        )
        if not accepted:
            return False, (
                f'{robot_id} predictive path acquisition outside envelope: '
                f's={follower_s:.3f}m lateral={follower_lat:.3f}m '
                f'heading={heading_error:.3f}rad gap={gap:.3f}m'
            ), follower_s, held_upstream
        self.get_logger().warning(
            'F2 V6.12.2 PATH-RELATIVE MERGE ACCEPTED | '
            f'robot={robot_id} | predecessor={predecessor} | '
            f'committed_s={target_s:.2f}m | actual_s={follower_s:.2f}m | '
            f'lateral={follower_lat:.2f}m | heading_error={heading_error:.2f}rad | '
            f'gap={gap:.2f}m | exact_point_landing=NOT_REQUIRED'
        )
        return True, '', follower_s, held_upstream

    def _v6_12_maybe_entry_spin(self, robot_id: str, start_s: float) -> Tuple[bool, str]:
        if not self.shared_path_spin_enabled_v6_12:
            return True, ''
        actual = self._robot_pose(robot_id)
        heading = self._v6_12_path_heading_at_s(start_s + 0.05)
        if actual is None or heading is None:
            return True, ''
        current_yaw = self._yaw_from_quaternion(actual.orientation)
        error = abs(self._angle_difference(heading, current_yaw))
        if error < self.shared_entry_behind_turn_rad_v6_12:
            return True, ''
        self.get_logger().warning(
            'F2 V6.12 PATH-SPIN START | '
            f'robot={robot_id} | event=MASTER_PATH_ENTRY_DIRECTLY_BEHIND | '
            f'heading_error={error:.3f}rad | threshold='
            f'{self.shared_entry_behind_turn_rad_v6_12:.3f}rad'
        )
        ok, reason = self._execute_heading_alignment(
            robot_id,
            heading,
            'v6_12_master_path_entry_behind',
            f'MASTER_PATH_{robot_id.upper()}_ENTRY_SPIN',
        )
        if ok:
            self.get_logger().warning(
                'F2 V6.12 PATH-SPIN COMPLETE | '
                f'robot={robot_id} | event=MASTER_PATH_ENTRY_DIRECTLY_BEHIND'
            )
        return ok, reason

    def _send_shared_follow_path_v6_12(
        self,
        robot_id: str,
        path: NavPath,
        final_s: float,
        command_end_s: float,
        label: str,
    ) -> GoalTicket:
        with self.lock:
            self.goal_generation[robot_id] += 1
            generation = self.goal_generation[robot_id]
        target = self._copy_pose_stamped(path.poses[-1])
        ticket = GoalTicket(
            robot_id=robot_id,
            generation=generation,
            target=target,
            label=label,
            execution_mode='FOLLOW_PATH_V6_12',
            follow_path=copy.deepcopy(path),
            follow_final_s=float(final_s),
            follow_command_end_s=float(command_end_s),
        )
        with self.lock:
            self.current_tickets[robot_id] = ticket
            self.route_style_paused_tickets.pop(robot_id, None)
            self.route_style_pause_failures.pop(robot_id, None)
        goal = FollowPath.Goal()
        goal.path = copy.deepcopy(path)
        goal.controller_id = f'__omokai_fleet_path__:{robot_id}|'
        goal.goal_checker_id = ''
        goal.progress_checker_id = ''
        accepted_event = ticket.accepted_event
        result_event = ticket.result_event
        future = self.shared_follow_path_router_client_v6_12.send_goal_async(goal)
        future.add_done_callback(
            lambda done, current=ticket, gen=generation,
            accepted=accepted_event, result=result_event:
            self._goal_response_cb(current, gen, accepted, result, done)
        )
        return ticket

    def _v6_12_publish_speed_limits(
        self,
        desired: Dict[str, float],
        hard: bool = False,
        force: bool = False,
        slew_percent_per_sec: Optional[float] = None,
    ) -> None:
        now = time.monotonic()
        changed: Dict[str, float] = {}
        slew = (
            self.shared_speed_slew_percent_per_sec_v6_12
            if slew_percent_per_sec is None
            else max(1.0, float(slew_percent_per_sec))
        )
        for robot_id, publisher in self.coupled_speed_limit_publishers.items():
            target = min(100.0, max(5.0, float(desired.get(robot_id, 100.0))))
            with self.lock:
                previous = self.coupled_last_speed_percent.get(robot_id, 100.0)
                previous_wall = self.shared_last_speed_update_wall_v6_12.get(robot_id, now)
            if force or hard:
                percent = target
            else:
                elapsed = max(0.0, now - previous_wall)
                max_delta = slew * elapsed
                percent = previous + min(max_delta, max(-max_delta, target - previous))
            percent = min(100.0, max(5.0, percent))
            with self.lock:
                self.shared_last_speed_update_wall_v6_12[robot_id] = now
            if not force and abs(percent - previous) < 1.0:
                continue
            message = SpeedLimit()
            message.header.stamp = self.get_clock().now().to_msg()
            message.percentage = True
            message.speed_limit = percent
            publisher.publish(message)
            with self.lock:
                self.coupled_last_speed_percent[robot_id] = percent
            changed[robot_id] = percent
        if changed:
            self.get_logger().info(
                'F2 V6.12 MASTER PATH SPEED LIMIT | '
                + ' | '.join(
                    f'{robot_id}={percent:.0f}%'
                    for robot_id, percent in sorted(changed.items())
                )
            )

    def _v6_12_update_spacing_governor(
        self,
        order: List[str],
        spacing: float,
        speed_ceiling_percent: Optional[float] = None,
        smooth_only: bool = False,
        slew_percent_per_sec: Optional[float] = None,
    ) -> Tuple[Dict[str, float], Dict[str, Tuple[float, float]]]:
        progress: Dict[str, Tuple[float, float]] = {}
        for robot_id in order:
            pose = self._robot_pose(robot_id)
            if pose is None:
                return {}, {}
            progress[robot_id] = self._v6_12_project_pose(pose)

        scores: Dict[str, float] = {order[0]: 0.0}
        details = []
        severe = False
        hard = False
        for index in range(1, len(order)):
            predecessor = order[index - 1]
            follower = order[index]
            gap = progress[predecessor][0] - progress[follower][0]
            error = gap - spacing
            magnitude = abs(error)
            if magnitude <= self.shared_spacing_deadband_m_v6_12:
                delta = 0.0
            else:
                delta = math.copysign(
                    min(
                        90.0,
                        self.shared_spacing_gain_percent_per_m_v6_12
                        * (magnitude - self.shared_spacing_deadband_m_v6_12),
                    ),
                    error,
                )
            if error >= self.shared_spacing_severe_error_m_v6_12:
                severe = True
            if error >= self.shared_spacing_hard_error_m_v6_12:
                hard = True
            scores[follower] = scores[predecessor] + delta
            details.append((predecessor, follower, gap, error, delta))

        floor = self.shared_spacing_normal_floor_percent_v6_12
        if severe:
            floor = self.shared_spacing_severe_floor_percent_v6_12
        if hard:
            floor = self.shared_spacing_hard_floor_percent_v6_12
        max_score = max(scores.values()) if scores else 0.0
        min_score = min(scores.values()) if scores else 0.0
        span = max_score - min_score
        allowed = 100.0 - floor
        scale = 1.0 if span <= allowed or span <= 1e-6 else allowed / span
        desired = {robot_id: 100.0 for robot_id in order}
        for robot_id in order:
            desired[robot_id] = max(
                floor,
                min(100.0, 100.0 - (max_score - scores[robot_id]) * scale),
            )

        # Hard catch-up protection: a robot ahead of a badly stretched gap is
        # immediately paced down, and that pacing propagates to every robot ahead
        # of it. This prevents a 0.50 m request from becoming a multi-metre train.
        for index in range(1, len(order)):
            predecessor = order[index - 1]
            follower = order[index]
            error = progress[predecessor][0] - progress[follower][0] - spacing
            if error >= self.shared_spacing_hard_error_m_v6_12:
                for upstream in order[:index]:
                    desired[upstream] = min(
                        desired[upstream],
                        self.shared_spacing_hard_floor_percent_v6_12,
                    )
                desired[follower] = max(desired[follower], 100.0)

        if speed_ceiling_percent is not None:
            ceiling = min(100.0, max(5.0, float(speed_ceiling_percent)))
            for robot_id in order:
                desired[robot_id] = min(desired[robot_id], ceiling)

        now = time.monotonic()
        if now - self.shared_last_speed_log_wall_v6_12 >= 1.0:
            self.shared_last_speed_log_wall_v6_12 = now
            detail_text = ' | '.join(
                f'{pre}->{fol}:gap_s={gap:.2f}m,err={err:+.2f}m,dv={delta:+.0f}%'
                for pre, fol, gap, err, delta in details
            )
            target_text = ','.join(
                f'{robot_id}={desired[robot_id]:.0f}%'
                for robot_id in order
            )
            self.get_logger().info(
                'F2 V6.12 SHARED PATH VELOCITY COORDINATION | '
                f'spacing={spacing:.2f}m | severe={severe} | hard={hard} | '
                f'{detail_text} | targets={target_text}'
            )
        self._v6_12_publish_speed_limits(
            desired,
            hard=(hard and not smooth_only),
            slew_percent_per_sec=slew_percent_per_sec,
        )
        return desired, progress

    def _v6_12_corner_event_ready(
        self,
        robot_id: str,
        current_s: float,
    ) -> Optional[Tuple[float, float, float, int]]:
        if not self.shared_path_spin_enabled_v6_12:
            return None
        with self.lock:
            events = list(self.shared_corner_events_v6_12)
            done = set(self.shared_corner_done_v6_12.get(robot_id, set()))
        for event in events:
            corner_s, outgoing, turn, key = event
            if key in done:
                continue
            if current_s > corner_s + 0.25:
                with self.lock:
                    self.shared_corner_done_v6_12[robot_id].add(key)
                continue
            if abs(corner_s - current_s) <= self.shared_corner_arrival_m_v6_12:
                return event
        return None

    def _v6_12_execute_corner_spin(
        self,
        robot_id: str,
        ticket: GoalTicket,
        event: Tuple[float, float, float, int],
        order: List[str],
    ) -> Tuple[Optional[GoalTicket], str]:
        corner_s, outgoing, turn, key = event
        self._v6_12_publish_speed_limits(
            {rid: self.shared_corner_group_pace_percent_v6_12 for rid in order},
            hard=True,
            force=True,
        )
        self.get_logger().warning(
            'F2 V6.12 PATH-SPIN START | '
            f'robot={robot_id} | event=SHARP_MASTER_PATH_TURN | '
            f'corner_s={corner_s:.2f}m | turn={turn:.3f}rad | '
            'all robots remain on the same master path; group is paced during alignment'
        )
        self._cancel_ticket_direct(
            ticket,
            'V6.12 sharp master-path corner alignment',
            self.follower_cancel_result_grace_sec,
        )
        ok, reason = self._execute_heading_alignment(
            robot_id,
            outgoing,
            'v6_12_sharp_master_path_turn',
            f'MASTER_PATH_{robot_id.upper()}_CORNER_SPIN',
        )
        if not ok:
            return None, reason
        with self.lock:
            self.shared_corner_done_v6_12[robot_id].add(key)
        remaining = self._v6_12_remaining_path_for_robot(robot_id)
        if remaining is None or len(remaining.poses) < 2:
            return None, f'{robot_id} has no remaining master path after corner Spin'
        with self.lock:
            final_s = self.shared_final_s_v6_12[robot_id]
            command_end = self.shared_command_end_s_v6_12[robot_id]
        new_ticket = self._send_shared_follow_path_v6_12(
            robot_id,
            remaining,
            final_s,
            command_end,
            f'v6_12_shared_path_after_corner_{key}',
        )
        if not self._wait_for_acceptance(new_ticket):
            return None, new_ticket.error or f'{robot_id} shared path resume rejected'
        self.get_logger().warning(
            'F2 V6.12 PATH-SPIN COMPLETE | '
            f'robot={robot_id} | event=SHARP_MASTER_PATH_TURN | corner_s={corner_s:.2f}m'
        )
        return new_ticket, ''

    def _v6_12_verify_final_slot(
        self,
        robot_id: str,
        desired_s: float,
    ) -> Tuple[bool, str, float, float, float]:
        actual = self._robot_pose(robot_id)
        target = self._v6_12_pose_at_s(desired_s)
        if actual is None or target is None:
            return False, 'missing final pose', float('inf'), float('inf'), float('inf')
        current_s, lateral = self._v6_12_project_pose(actual)
        s_error = abs(current_s - desired_s)
        pos_error, yaw_error = self._pose_errors(actual, target.pose)
        ok = (
            s_error <= self.shared_final_s_tolerance_m_v6_12
            and lateral <= self.shared_final_lateral_tolerance_m_v6_12
            and pos_error <= self.shared_final_position_tolerance_m_v6_12
            and yaw_error <= self.shared_final_yaw_tolerance_rad_v6_12
        )
        detail = (
            f's_error={s_error:.3f}m lateral={lateral:.3f}m '
            f'position_error={pos_error:.3f}m yaw_error={yaw_error:.3f}rad'
        )
        return ok, detail, s_error, lateral, pos_error

    def _v6_12_reissue_final_correction(
        self,
        robot_id: str,
        desired_s: float,
        correction: int,
    ) -> Optional[GoalTicket]:
        pose = self._robot_pose(robot_id)
        if pose is None:
            return None
        current_s, _lateral = self._v6_12_project_pose(pose)
        command_end = min(
            self.shared_master_length_v6_12,
            desired_s + self.shared_final_endpoint_compensation_m_v6_12,
        )
        path = self._v6_12_path_slice(current_s, command_end)
        if path is None or len(path.poses) < 2:
            # If translational correction is already tiny, use exact heading/pose
            # NavigateToPose only as a final settle operation on the master slot.
            target = self._v6_12_pose_at_s(desired_s)
            if target is None:
                return None
            nav_ticket = self._send_goal(
                robot_id,
                target,
                f'v6_12_final_exact_pose_{correction}',
            )
            return nav_ticket
        return self._send_shared_follow_path_v6_12(
            robot_id,
            path,
            desired_s,
            command_end,
            f'v6_12_final_shared_path_correction_{correction}',
        )

    def _complete_true_shared_master_path_v6_12(self, leader: str) -> None:
        self._reset_coupled_speed_limits()
        drain_ok, drain_reason = self._drain_terminal_router_ownership()
        if not drain_ok:
            self._fail_mission(drain_reason)
            return
        with self.lock:
            self.mission_terminalized = True
            self.phase = 'SUCCEEDED'
            self.detail = (
                'Robot 1, Robot 2 and Robot 3 completed one exact shared master path '
                'at arc-length column spacing'
            )
            self.completed_wall = time.monotonic()
            self.active = False
            self.active_goal_robots.clear()
            self.current_tickets.clear()
            self.route_style_paused_tickets.clear()
            self.route_style_pause_failures.clear()
            self.fleet_front_pause_active = False
            self.fleet_front_resume_clear_since_wall = None
            self._reset_coordinated_pause_resume_state_locked()
            self.paused_by_f2.clear()
            self.predictive_acquisition_hold_robots_v6_12_2.clear()
            self.predictive_acquisition_hold_reason_v6_12_2 = ''
            self.continuous_formation_hold_robots_v7_1.clear()
            self.continuous_formation_hold_reason_v7_1 = ''
            self.continuous_formation_hold_candidate_since_v7_1 = None
            self.retry_hold_active = False
            self.retry_hold_reason = ''
            self.retry_hold_robot = ''
            self.finalization_hold_active = False
            self.finalization_active_robot = ''
            self.finalization_hold_reason = ''
            self.finalization_stage = ''
            self.released_followers = set(self.ordered_robots[1:])
        self.get_logger().info(
            'F2 V6.12 TRUE SHARED MASTER PATH SUCCEEDED | '
            f'mission={self.mission_id} | leader={leader} | '
            f'path_length={self.shared_master_length_v6_12:.2f}m | '
            f'spacing={self.spacing_m:.2f}m'
        )
        self._release_fleet_ownership()
        self._publish_status()

    def _run_true_shared_master_path_v6_12(
        self,
        leader: str,
        order: List[str],
        goal: PoseStamped,
        spacing: float,
    ) -> None:
        if not self._wait_for_ownership_confirmation(5.0):
            self._fail_mission('fleet ownership was not observed on /omokai/fleet/state')
            return
        if not self.shared_follow_path_router_client_v6_12.wait_for_server(
            timeout_sec=self.router_wait_timeout_sec
        ):
            self._fail_mission(
                'V6.12 shared FollowPath router unavailable: '
                f'{self.shared_follow_path_router_action_v6_12}'
            )
            return

        initial: Dict[str, Pose] = {}
        for robot_id in order:
            pose = self._robot_pose(robot_id)
            if pose is None:
                self._fail_mission(f'no live pose for {robot_id}')
                return
            initial[robot_id] = pose
        with self.lock:
            self.initial_poses = {
                rid: self._copy_pose(pose) for rid, pose in initial.items()
            }
        self._record_target(leader, goal)
        self._set_phase(
            'MASTER_PATH_PLANNING',
            'Computing exactly one leader global path before Fleet motion; '
            'followers will not run their own planners after path acquisition',
        )
        master, reason = self._v6_12_compute_master_path(
            leader, initial[leader], goal, spacing, len(order)
        )
        if master is None:
            self._fail_mission(reason)
            return

        with self.lock:
            path_end_s = self.shared_master_length_v6_12
        if path_end_s < spacing * max(1, len(order) - 1) + 0.30:
            self._fail_mission(
                'shared master path is too short for requested formation spacing'
            )
            return

        # Final locations are defined only by arc distance on the exact master path.
        for index, robot_id in enumerate(order):
            desired_final_s = max(0.0, path_end_s - index * spacing)
            command_end_s = desired_final_s
            if index > 0:
                command_end_s = min(
                    path_end_s,
                    desired_final_s + self.shared_final_endpoint_compensation_m_v6_12,
                )
            with self.lock:
                self.shared_final_s_v6_12[robot_id] = desired_final_s
                self.shared_command_end_s_v6_12[robot_id] = command_end_s

        # Leader enters the real master path first. Followers do NOT receive
        # breadcrumb goals. V6.12.2 gives each follower one predictive rolling
        # intercept, then switches it to FollowPath on this same frozen path.
        leader_path = self._v6_12_path_slice(0.0, self.shared_command_end_s_v6_12[leader])
        if leader_path is None or len(leader_path.poses) < 2:
            self._fail_mission('could not build leader shared master path')
            return
        entry_ok, entry_reason = self._v6_12_maybe_entry_spin(leader, 0.0)
        if not entry_ok:
            self._fail_mission(entry_reason)
            return
        tickets: Dict[str, GoalTicket] = {
            leader: self._send_shared_follow_path_v6_12(
                leader,
                leader_path,
                self.shared_final_s_v6_12[leader],
                self.shared_command_end_s_v6_12[leader],
                'v6_12_shared_master_path_leader',
            )
        }
        if not self._wait_for_acceptance(tickets[leader]):
            self._fail_mission(tickets[leader].error or 'leader shared FollowPath rejected')
            return
        acquired: List[str] = [leader]
        with self.lock:
            self.released_followers = set()
        self.get_logger().warning(
            'F2 V6.12 MASTER PATH ACQUIRED | robot=' + leader +
            ' | s=0.00m | role=leader | exact shared path execution started'
        )

        # V6.12.2 predictive rolling acquisition. Each predecessor first opens a
        # small clearance above the requested spacing. The follower then receives
        # one fixed future intercept station on the SAME master path. While that
        # merge is in flight, the predecessor/upstream train is smoothly paced.
        # A true router-preserved FollowPath hold is used only if the follower
        # still cannot close the predicted gap at minimum rolling pace.
        with self.lock:
            self.predictive_acquisition_hold_robots_v6_12_2.clear()
            self.predictive_acquisition_hold_reason_v6_12_2 = ''

        for index in range(1, len(order)):
            follower = order[index]
            predecessor = order[index - 1]
            upstream = list(order[:index])
            release_s = spacing + self.predictive_release_extra_m_v6_12_2
            self._set_phase(
                f'PREDICTIVE_ACQUIRE_{follower.upper()}',
                f'{follower} waiting for {predecessor} to open {release_s:.2f}m '
                'rolling clearance before predictive interception',
            )
            acquire_deadline = time.monotonic() + self.pre_slot_timeout_sec
            previous_pred_s = None
            previous_pred_wall = None
            predecessor_speed_seed = self.predictive_nominal_follower_speed_mps_v6_12_2
            while time.monotonic() < acquire_deadline:
                if self.cancel_event.is_set():
                    self._cancel_mission('cancel during V6.12.2 predictive path acquisition')
                    return
                self._synchronize_holds()
                if len(upstream) > 1:
                    self._v6_12_update_spacing_governor(
                        upstream,
                        spacing,
                        smooth_only=True,
                        slew_percent_per_sec=(
                            self.predictive_upstream_slew_percent_per_sec_v6_12_2
                        ),
                    )
                pred_pose = self._robot_pose(predecessor)
                if pred_pose is None:
                    time.sleep(self.control_period)
                    continue
                pred_s, _pred_lat = self._v6_12_project_pose(pred_pose)
                now = time.monotonic()
                if previous_pred_s is not None and previous_pred_wall is not None:
                    dt = max(1e-3, now - previous_pred_wall)
                    measured = max(0.0, (pred_s - previous_pred_s) / dt)
                    measured = min(
                        self.predictive_max_path_speed_mps_v6_12_2,
                        measured,
                    )
                    predecessor_speed_seed = (
                        0.75 * predecessor_speed_seed + 0.25 * measured
                    )
                previous_pred_s = pred_s
                previous_pred_wall = now
                if pred_s >= release_s:
                    break
                time.sleep(self.control_period)
            else:
                self._fail_mission(
                    f'{predecessor} did not open the V6.12.2 predictive merge clearance for {follower}'
                )
                return

            if self.predictive_merge_v6_12_2_enabled:
                stage_ok, stage_reason, follower_s, held_upstream = (
                    self._v6_12_2_predictive_stage_robot(
                        follower,
                        predecessor,
                        upstream,
                        spacing,
                        index,
                        predecessor_speed_seed,
                    )
                )
            else:
                stage_ok, stage_reason = self._v6_12_stage_robot(
                    follower, 0.0, index
                )
                actual = self._robot_pose(follower)
                follower_s = (
                    self._v6_12_project_pose(actual)[0]
                    if actual is not None else 0.0
                )
                held_upstream = []

            if not stage_ok:
                if held_upstream:
                    with self.lock:
                        self.predictive_acquisition_hold_robots_v6_12_2.difference_update(
                            held_upstream
                        )
                self._fail_mission(stage_reason)
                return

            actual = self._robot_pose(follower)
            if actual is None:
                self._fail_mission(f'no live pose after {follower} path acquisition')
                return
            follower_s, follower_lat = self._v6_12_project_pose(actual)
            spin_ok, spin_reason = self._v6_12_maybe_entry_spin(follower, follower_s)
            if not spin_ok:
                self._fail_mission(spin_reason)
                return
            follower_path = self._v6_12_path_slice(
                max(0.0, follower_s),
                self.shared_command_end_s_v6_12[follower],
            )
            if follower_path is None or len(follower_path.poses) < 2:
                self._fail_mission(f'could not build exact shared path for {follower}')
                return
            follower_ticket = self._send_shared_follow_path_v6_12(
                follower,
                follower_path,
                self.shared_final_s_v6_12[follower],
                self.shared_command_end_s_v6_12[follower],
                f'v6_12_2_shared_master_path_follower_{index}',
            )
            if not self._wait_for_acceptance(follower_ticket):
                self._fail_mission(
                    follower_ticket.error or f'{follower} shared FollowPath rejected'
                )
                return
            tickets[follower] = follower_ticket
            acquired.append(follower)
            with self.lock:
                self.released_followers.add(follower)
            self.get_logger().warning(
                'F2 V6.12 MASTER PATH ACQUIRED | '
                f'robot={follower} | actual_s={follower_s:.2f}m | '
                f'lateral={follower_lat:.2f}m | '
                'entry_mode=PREDICTIVE_ROLLING_INTERCEPT | '
                'independent planner use after acquisition=DISABLED'
            )

            # Do not resume the upstream group until the joining robot has a live
            # shared FollowPath front action. Then release the rare true hold once,
            # through the normal internal preserved-path resume mechanism.
            if held_upstream:
                resume_ok, resume_reason = self._v6_12_2_resume_upstream_hold(
                    held_upstream,
                    follower,
                )
                if not resume_ok:
                    self._fail_mission(resume_reason)
                    return

            self._v6_12_update_spacing_governor(
                acquired,
                spacing,
                smooth_only=True,
                slew_percent_per_sec=(
                    self.predictive_upstream_slew_percent_per_sec_v6_12_2
                ),
            )

        self._set_phase(
            'MASTER_PATH_CRUISE',
            'ALL THREE ACTIVE on one frozen master path; arc-length gap controller '
            'continuously switches speeds to maintain equal spacing',
        )
        self.get_logger().warning(
            'F2 V6.12 ALL ROBOTS ON ONE PATH | '
            f'path_length={path_end_s:.2f}m | spacing={spacing:.2f}m | '
            'normal follower breadcrumb NavigateToPose replanning=DISABLED'
        )

        final_corrections = {robot_id: 0 for robot_id in order}
        completed: Set[str] = set()
        deadline = time.monotonic() + self.leader_goal_timeout_sec

        while time.monotonic() < deadline:
            if self.cancel_event.is_set():
                self._cancel_mission('fleet cancel received during V6.12 shared path')
                return
            self._synchronize_holds()

            # Route-style Fleet pause cancels only the current FollowPath front
            # action. Resume reconstructs a suffix from current S; no planner runs.
            for robot_id in order:
                ticket = tickets[robot_id]
                if ticket.result_event.is_set() and ticket.fleet_pause_requested:
                    resumed, held_duration, resume_reason = (
                        self._wait_for_route_style_ticket_resume(ticket)
                    )
                    if not resumed:
                        self._cancel_mission(resume_reason or 'V6.12 resume canceled')
                        return
                    deadline += held_duration
                    self.get_logger().warning(
                        'F2 V6.12 SHARED PATH RESUMED | '
                        f'robot={robot_id} | held={held_duration:.1f}s | '
                        'remaining suffix rebuilt from the SAME master path'
                    )

            _desired, progress = self._v6_12_update_spacing_governor(order, spacing)
            if not progress:
                time.sleep(self.control_period)
                continue

            # Spin is path-event-only. Normal curves and ordinary follower geometry
            # never create a pre-spin stage.
            spin_performed = False
            for robot_id in order:
                if robot_id in completed:
                    continue
                ticket = tickets[robot_id]
                if ticket.result_event.is_set():
                    continue
                event = self._v6_12_corner_event_ready(
                    robot_id, progress[robot_id][0]
                )
                if event is None:
                    continue
                new_ticket, spin_reason = self._v6_12_execute_corner_spin(
                    robot_id, ticket, event, order
                )
                if new_ticket is None:
                    self._fail_mission(spin_reason)
                    return
                tickets[robot_id] = new_ticket
                spin_performed = True
                break
            if spin_performed:
                time.sleep(self.control_period)
                continue

            for robot_id in order:
                if robot_id in completed:
                    continue
                ticket = tickets[robot_id]
                if not ticket.result_event.is_set():
                    continue
                if ticket.fleet_pause_requested:
                    continue
                if ticket.status != GoalStatus.STATUS_SUCCEEDED:
                    retry_count = self.shared_path_retry_count_by_robot_v6_12[robot_id]
                    if retry_count >= self.shared_path_retry_count_v6_12:
                        self._fail_mission(
                            ticket.error or f'{robot_id} shared FollowPath aborted'
                        )
                        return
                    ready_deadline = (
                        time.monotonic() + self.shared_path_retry_ready_timeout_sec_v6_12
                    )
                    while time.monotonic() < ready_deadline:
                        ready, _reason = self._resume_robot_is_ready(robot_id)
                        if ready:
                            break
                        if self.cancel_event.is_set():
                            self._cancel_mission('cancel during V6.12 path recovery wait')
                            return
                        self._synchronize_holds()
                        time.sleep(0.10)
                    else:
                        self._fail_mission(
                            f'{robot_id} did not become ready for shared-path retry'
                        )
                        return
                    remaining = self._v6_12_remaining_path_for_robot(robot_id)
                    if remaining is None or len(remaining.poses) < 2:
                        self._fail_mission(
                            f'{robot_id} has no remaining shared path for retry'
                        )
                        return
                    self.shared_path_retry_count_by_robot_v6_12[robot_id] += 1
                    retry_ticket = self._send_shared_follow_path_v6_12(
                        robot_id,
                        remaining,
                        self.shared_final_s_v6_12[robot_id],
                        self.shared_command_end_s_v6_12[robot_id],
                        'v6_12_shared_path_retry_'
                        f'{self.shared_path_retry_count_by_robot_v6_12[robot_id]}',
                    )
                    if not self._wait_for_acceptance(retry_ticket):
                        self._fail_mission(
                            retry_ticket.error or 'shared path retry rejected'
                        )
                        return
                    tickets[robot_id] = retry_ticket
                    continue

                desired_s = self.shared_final_s_v6_12[robot_id]
                verified, detail, _s_err, _lat, _pos = self._v6_12_verify_final_slot(
                    robot_id, desired_s
                )
                if verified:
                    completed.add(robot_id)
                    self.get_logger().warning(
                        'F2 V6.12 SHARED FINAL SLOT VERIFIED | '
                        f'robot={robot_id} | target_s={desired_s:.2f}m | {detail}'
                    )
                    continue
                if final_corrections[robot_id] >= self.shared_final_corrections_v6_12:
                    self._fail_mission(
                        f'{robot_id} shared final slot not met after bounded corrections; {detail}'
                    )
                    return
                final_corrections[robot_id] += 1
                self.get_logger().warning(
                    'F2 V6.12 SHARED FINAL CORRECTION | '
                    f'robot={robot_id} | attempt={final_corrections[robot_id]}/'
                    f'{self.shared_final_corrections_v6_12} | {detail}'
                )
                corrected = self._v6_12_reissue_final_correction(
                    robot_id, desired_s, final_corrections[robot_id]
                )
                if corrected is None or not self._wait_for_acceptance(corrected):
                    self._fail_mission(
                        f'{robot_id} final correction could not be dispatched'
                    )
                    return
                tickets[robot_id] = corrected

            if len(completed) == len(order):
                final_progress = {}
                for robot_id in order:
                    pose = self._robot_pose(robot_id)
                    if pose is None:
                        self._fail_mission(f'missing final pose for {robot_id}')
                        return
                    final_progress[robot_id] = self._v6_12_project_pose(pose)[0]
                gap_text = []
                for index in range(1, len(order)):
                    gap = final_progress[order[index - 1]] - final_progress[order[index]]
                    gap_text.append(f'{order[index - 1]}->{order[index]}={gap:.2f}m')
                    if abs(gap - spacing) > self.shared_final_s_tolerance_m_v6_12:
                        self._fail_mission(
                            'V6.12 final shared-path gap outside tolerance: '
                            + ' | '.join(gap_text)
                        )
                        return
                self.get_logger().warning(
                    'F2 V6.12 FINAL EQUAL SPACING CONFIRMED | ' + ' | '.join(gap_text)
                )
                self._complete_true_shared_master_path_v6_12(leader)
                return

            time.sleep(self.control_period)

        self._fail_mission('V6.12 true shared master-path mission timed out')

    def _trail_reset_v6_11(self, leader_pose: Pose) -> None:
        with self.lock:
            self.trail_v6_11 = [(0.0, self._copy_pose(leader_pose))]
            self.trail_length_m_v6_11 = 0.0
            self.trail_target_s_v6_11.clear()
            self.trail_entry_spin_done_v6_11.clear()
            self.trail_final_targets_v6_11.clear()
            for robot_id in self.robot_ids:
                self.trail_corner_spin_done_v6_11[robot_id].clear()
                self.trail_plan_spin_done_v6_11[robot_id].clear()
                self.trail_target_sequence_v6_11[robot_id] = 0
        self.get_logger().warning(
            'F2 V6.11 MASTER TRAIL STARTED | leader trail arc-length=0.00m | '
            'followers will consume stable breadcrumbs from this one route lineage'
        )

    def _trail_record_leader_pose_v6_11(
        self, pose: Pose, force: bool = False
    ) -> None:
        with self.lock:
            if not self.trail_v6_11:
                self.trail_v6_11 = [(0.0, self._copy_pose(pose))]
                self.trail_length_m_v6_11 = 0.0
                return
            last_s, last_pose = self.trail_v6_11[-1]
        dx = float(pose.position.x) - float(last_pose.position.x)
        dy = float(pose.position.y) - float(last_pose.position.y)
        distance = math.hypot(dx, dy)
        if not force and distance < self.trail_sample_distance_m_v6_11:
            return
        if distance <= 1e-6:
            if force:
                with self.lock:
                    self.trail_v6_11[-1] = (last_s, self._copy_pose(pose))
            return
        sample = self._copy_pose(pose)
        sample.orientation = self._quaternion_from_yaw(math.atan2(dy, dx))
        with self.lock:
            new_s = self.trail_v6_11[-1][0] + distance
            self.trail_v6_11.append((new_s, sample))
            self.trail_length_m_v6_11 = new_s

    def _trail_snapshot_v6_11(self) -> List[Tuple[float, Pose]]:
        with self.lock:
            return [(s, self._copy_pose(pose)) for s, pose in self.trail_v6_11]

    def _trail_pose_at_s_v6_11(self, requested_s: float) -> Optional[Pose]:
        trail = self._trail_snapshot_v6_11()
        if not trail:
            return None
        target_s = min(max(0.0, float(requested_s)), trail[-1][0])
        if len(trail) == 1:
            return self._copy_pose(trail[0][1])
        for index in range(1, len(trail)):
            s0, p0 = trail[index - 1]
            s1, p1 = trail[index]
            if target_s > s1 and index < len(trail) - 1:
                continue
            span = max(1e-9, s1 - s0)
            t = min(1.0, max(0.0, (target_s - s0) / span))
            pose = Pose()
            pose.position.x = float(p0.position.x) + t * (float(p1.position.x) - float(p0.position.x))
            pose.position.y = float(p0.position.y) + t * (float(p1.position.y) - float(p0.position.y))
            pose.position.z = 0.0
            heading = math.atan2(
                float(p1.position.y) - float(p0.position.y),
                float(p1.position.x) - float(p0.position.x),
            )
            pose.orientation = self._quaternion_from_yaw(heading)
            return pose
        return self._copy_pose(trail[-1][1])

    def _trail_heading_at_s_v6_11(self, requested_s: float) -> Optional[float]:
        pose = self._trail_pose_at_s_v6_11(requested_s)
        if pose is None:
            return None
        return self._yaw_from_quaternion(pose.orientation)

    def _trail_project_progress_v6_11(
        self, pose: Pose
    ) -> Tuple[float, float, float]:
        trail = self._trail_snapshot_v6_11()
        if not trail:
            return 0.0, math.inf, self._yaw_from_quaternion(pose.orientation)
        if len(trail) == 1:
            return (
                0.0,
                self._distance(pose, trail[0][1]),
                self._yaw_from_quaternion(trail[0][1].orientation),
            )
        px = float(pose.position.x)
        py = float(pose.position.y)
        best_s = 0.0
        best_dist = math.inf
        best_heading = self._yaw_from_quaternion(trail[0][1].orientation)
        for index in range(1, len(trail)):
            s0, p0 = trail[index - 1]
            s1, p1 = trail[index]
            x0 = float(p0.position.x)
            y0 = float(p0.position.y)
            dx = float(p1.position.x) - x0
            dy = float(p1.position.y) - y0
            norm2 = dx * dx + dy * dy
            if norm2 <= 1e-12:
                continue
            t = ((px - x0) * dx + (py - y0) * dy) / norm2
            t = min(1.0, max(0.0, t))
            qx = x0 + t * dx
            qy = y0 + t * dy
            dist = math.hypot(px - qx, py - qy)
            if dist < best_dist:
                best_dist = dist
                best_s = s0 + t * (s1 - s0)
                best_heading = math.atan2(dy, dx)
        return best_s, best_dist, best_heading

    def _trail_plan_cb_v6_11(self, robot_id: str, message: NavPath) -> None:
        """Keep the latest Nav2 global path only for path-event Spin decisions."""
        if not self.trail_convoy_enabled_v6_11:
            return
        poses = [self._copy_pose(stamped.pose) for stamped in message.poses]
        if len(poses) < 2:
            return
        with self.lock:
            self.trail_latest_plan_v6_11[robot_id] = poses
            self.trail_latest_plan_wall_v6_11[robot_id] = time.monotonic()

    @staticmethod
    def _trail_plan_corner_key_v6_11(pose: Pose) -> Tuple[int, int]:
        # 10 cm map-space quantization survives ordinary Nav2 replans without
        # allowing the same physical corner to trigger Spin repeatedly.
        return (
            int(round(float(pose.position.x) * 10.0)),
            int(round(float(pose.position.y) * 10.0)),
        )

    def _trail_planned_sharp_turn_ready_v6_11(
        self, robot_id: str, current_pose: Pose
    ) -> Optional[Tuple[Tuple[int, int], float, float, float]]:
        """Return a sharp Nav2 path event only when the robot is at that corner.

        This decision comes from the actual Nav2 /plan polyline, never from the
        vector to a moving follower target. Therefore ordinary follower targets
        behind a robot cannot recreate the old V6.10 automatic PRE_SPIN.
        """
        with self.lock:
            poses = [
                self._copy_pose(p)
                for p in self.trail_latest_plan_v6_11.get(robot_id, [])
            ]
            received = float(
                self.trail_latest_plan_wall_v6_11.get(robot_id, 0.0)
            )
            already = set(
                self.trail_plan_spin_done_v6_11.get(robot_id, set())
            )
        if (
            len(poses) < 4
            or time.monotonic() - received > self.trail_plan_stale_sec_v6_11
        ):
            return None

        cumulative = [0.0]
        for i in range(1, len(poses)):
            cumulative.append(
                cumulative[-1]
                + math.hypot(
                    float(poses[i].position.x)
                    - float(poses[i - 1].position.x),
                    float(poses[i].position.y)
                    - float(poses[i - 1].position.y),
                )
            )
        if cumulative[-1] <= 0.05:
            return None

        nearest_i = min(
            range(len(poses)),
            key=lambda i: math.hypot(
                float(current_pose.position.x) - float(poses[i].position.x),
                float(current_pose.position.y) - float(poses[i].position.y),
            ),
        )
        current_s = cumulative[nearest_i]
        max_s = current_s + self.trail_plan_spin_lookahead_m_v6_11
        window = self.trail_turn_window_m_v6_11

        def index_near_s(value: float) -> int:
            return min(
                range(len(cumulative)),
                key=lambda j: abs(cumulative[j] - value),
            )

        def heading_between(a: int, b: int) -> Optional[float]:
            if a == b:
                return None
            dx = float(poses[b].position.x) - float(poses[a].position.x)
            dy = float(poses[b].position.y) - float(poses[a].position.y)
            if math.hypot(dx, dy) <= 1e-5:
                return None
            return math.atan2(dy, dx)

        for i in range(max(1, nearest_i), len(poses) - 1):
            corner_s = cumulative[i]
            if corner_s < current_s - 0.03:
                continue
            if corner_s > max_s:
                break
            before_i = index_near_s(max(0.0, corner_s - window))
            after_i = index_near_s(
                min(cumulative[-1], corner_s + window)
            )
            before = heading_between(before_i, i)
            after = heading_between(i, after_i)
            if before is None or after is None:
                continue
            turn = abs(self._angle_difference(after, before))
            if turn < self.trail_sharp_turn_rad_v6_11:
                continue
            key = self._trail_plan_corner_key_v6_11(poses[i])
            if key in already:
                continue
            distance_to_corner = max(0.0, corner_s - current_s)
            if distance_to_corner > self.trail_turn_arrival_m_v6_11:
                return None
            return key, after, turn, distance_to_corner
        return None

    def _trail_handle_leader_planned_spin_v6_11(
        self,
        leader: str,
        leader_ticket: GoalTicket,
        final_goal: PoseStamped,
    ) -> Tuple[GoalTicket, bool, str, float]:
        """Spin at a truly sharp corner in the leader's actual Nav2 plan."""
        if not self.trail_spin_enabled_v6_11:
            return leader_ticket, False, '', 0.0
        current = self._robot_pose(leader)
        if current is None:
            return leader_ticket, False, '', 0.0
        event = self._trail_planned_sharp_turn_ready_v6_11(leader, current)
        if event is None:
            return leader_ticket, False, '', 0.0
        key, outgoing_heading, turn, distance_to_corner = event
        started = time.monotonic()
        self._trail_group_pace_for_spin_v6_11(leader)
        self._set_phase(
            'TRAIL_LEADER_PATH_SPIN',
            (
                f'{leader} reached a sharp corner in the actual Nav2 path; '
                'the convoy is paced while the leader aligns with the outgoing path'
            ),
        )
        self.get_logger().warning(
            'F2 V6.11 PATH-SPIN START | '
            f'robot={leader} | event=SHARP_NAV2_PATH_TURN | '
            f'turn={turn:.3f}rad | corner_distance={distance_to_corner:.3f}m | '
            f'outgoing_heading={outgoing_heading:.3f}rad'
        )
        if not self._cancel_ticket_direct(
            leader_ticket,
            'V6.11 sharp Nav2 path turn alignment',
            self.leader_cancel_result_grace_sec,
        ):
            return (
                leader_ticket,
                True,
                f'{leader} could not cancel for path Spin',
                time.monotonic() - started,
            )
        ok, reason = self._execute_heading_alignment(
            leader,
            outgoing_heading,
            'sharp_nav2_path_turn',
            'TRAIL_LEADER_PATH_SPIN',
        )
        if not ok:
            return leader_ticket, True, reason, time.monotonic() - started
        with self.lock:
            self.trail_plan_spin_done_v6_11[leader].add(key)
            spin_number = len(self.trail_plan_spin_done_v6_11[leader])
        self.get_logger().warning(
            'F2 V6.11 PATH-SPIN COMPLETE | '
            f'robot={leader} | event=SHARP_NAV2_PATH_TURN'
        )
        self._record_target(leader, final_goal)
        new_ticket = self._send_goal(
            leader,
            final_goal,
            f'leader_final_goal_after_path_spin_{spin_number}',
        )
        if not self._wait_for_acceptance(new_ticket):
            return (
                new_ticket,
                True,
                new_ticket.error
                or f'{leader} final goal rejected after path Spin',
                time.monotonic() - started,
            )
        return new_ticket, True, '', time.monotonic() - started

    def _trail_corner_key_v6_11(self, corner_s: float) -> int:
        return int(round(float(corner_s) / self.trail_turn_scan_step_m_v6_11))

    def _trail_find_sharp_turn_v6_11(
        self, start_s: float, end_s: float
    ) -> Optional[Tuple[float, float, float]]:
        with self.lock:
            length = self.trail_length_m_v6_11
        window = self.trail_turn_window_m_v6_11
        lo = max(window, float(start_s) + 0.02)
        hi = min(length - window, float(end_s))
        if hi <= lo:
            return None
        best: Optional[Tuple[float, float, float]] = None
        s_cursor = lo
        while s_cursor <= hi + 1e-9:
            before = self._trail_heading_at_s_v6_11(s_cursor - window)
            after = self._trail_heading_at_s_v6_11(s_cursor + window)
            if before is not None and after is not None:
                turn = abs(self._angle_difference(after, before))
                if turn >= self.trail_sharp_turn_rad_v6_11:
                    if best is None or turn > best[2]:
                        best = (s_cursor, after, turn)
            s_cursor += self.trail_turn_scan_step_m_v6_11
        return best

    def _trail_group_pace_for_spin_v6_11(self, spinning_robot: str) -> None:
        with self.lock:
            order = list(self.ordered_robots)
        desired = {robot_id: 100.0 for robot_id in order}
        for robot_id in order:
            if robot_id != spinning_robot:
                desired[robot_id] = self.trail_spin_group_pace_percent_v6_11
        self._publish_sequential_speed_limits(desired, force=True)
        self.get_logger().warning(
            'F2 V6.11 PATH-SPIN GROUP PACE | '
            f'spinning={spinning_robot} | companions='
            f'{self.trail_spin_group_pace_percent_v6_11:.0f}% | '
            'the convoy is paced while the sharp path event is aligned'
        )

    def _trail_maybe_spin_initial_goal_v6_11(
        self, robot_id: str, target: PoseStamped, label: str
    ) -> Tuple[bool, str]:
        if not self.trail_spin_enabled_v6_11:
            return True, 'path spin disabled'
        current = self._robot_pose(robot_id)
        if current is None:
            return False, f'no live pose for {robot_id} during initial path check'
        dx = float(target.pose.position.x) - float(current.position.x)
        dy = float(target.pose.position.y) - float(current.position.y)
        if math.hypot(dx, dy) < 0.12:
            return True, 'goal translation too small for path-entry spin'
        heading = math.atan2(dy, dx)
        current_yaw = self._yaw_from_quaternion(current.orientation)
        turn = abs(self._angle_difference(heading, current_yaw))
        if turn < self.trail_entry_behind_turn_rad_v6_11:
            return True, 'goal is not directly behind robot'
        self._set_phase(
            f'TRAIL_{robot_id.upper()}_ENTRY_SPIN',
            f'{robot_id} actual mission direction starts behind the robot; aligning once before trail entry',
        )
        self.get_logger().warning(
            'F2 V6.11 PATH-SPIN START | '
            f'robot={robot_id} | event=GOAL_DIRECTLY_BEHIND | label={label} | '
            f'turn={turn:.3f}rad | target_heading={heading:.3f}rad'
        )
        ok, reason = self._execute_heading_alignment(
            robot_id, heading, label, f'TRAIL_{robot_id.upper()}_ENTRY_SPIN'
        )
        if ok:
            self.get_logger().warning(
                f'F2 V6.11 PATH-SPIN COMPLETE | robot={robot_id} | event=GOAL_DIRECTLY_BEHIND'
            )
        return ok, reason

    def _trail_maybe_spin_entry_v6_11(
        self, robot_id: str, current_s: float
    ) -> Tuple[bool, str]:
        if robot_id in self.trail_entry_spin_done_v6_11:
            return True, 'trail entry already checked'
        heading = self._trail_heading_at_s_v6_11(current_s + 0.12)
        current = self._robot_pose(robot_id)
        if heading is None or current is None:
            return True, 'trail tangent unavailable'
        turn = abs(self._angle_difference(heading, self._yaw_from_quaternion(current.orientation)))
        self.trail_entry_spin_done_v6_11.add(robot_id)
        if not self.trail_spin_enabled_v6_11 or turn < self.trail_entry_behind_turn_rad_v6_11:
            return True, 'trail entry tangent is not behind robot'
        self._trail_group_pace_for_spin_v6_11(robot_id)
        self.get_logger().warning(
            'F2 V6.11 PATH-SPIN START | '
            f'robot={robot_id} | event=TRAIL_ENTRY_BEHIND | turn={turn:.3f}rad | '
            'temporary follower-target geometry is ignored; this decision comes from the master trail tangent'
        )
        ok, reason = self._execute_heading_alignment(
            robot_id, heading, 'trail_entry', f'TRAIL_{robot_id.upper()}_ENTRY_SPIN'
        )
        if ok:
            self.get_logger().warning(
                f'F2 V6.11 PATH-SPIN COMPLETE | robot={robot_id} | event=TRAIL_ENTRY_BEHIND'
            )
        return ok, reason

    def _trail_handle_corner_spin_v6_11(
        self, robot_id: str, current_s: float, candidate_s: float
    ) -> Tuple[bool, float, str]:
        event = self._trail_find_sharp_turn_v6_11(current_s, candidate_s)
        if event is None:
            return True, candidate_s, ''
        corner_s, outgoing_heading, turn = event
        key = self._trail_corner_key_v6_11(corner_s)
        if key in self.trail_corner_spin_done_v6_11[robot_id]:
            return True, candidate_s, ''
        distance_to_corner = corner_s - current_s
        if distance_to_corner > self.trail_turn_arrival_m_v6_11:
            # Do not send a target beyond the sharp corner. The stable breadcrumb
            # ends at the turn so the next dispatch can perform the path event.
            return True, corner_s, 'approach sharp trail corner'
        self._trail_group_pace_for_spin_v6_11(robot_id)
        self.get_logger().warning(
            'F2 V6.11 PATH-SPIN START | '
            f'robot={robot_id} | event=SHARP_TRAIL_TURN | corner_s={corner_s:.2f}m | '
            f'turn={turn:.3f}rad | outgoing_heading={outgoing_heading:.3f}rad'
        )
        ok, reason = self._execute_heading_alignment(
            robot_id, outgoing_heading, 'sharp_trail_turn',
            f'TRAIL_{robot_id.upper()}_SHARP_TURN_SPIN',
        )
        if not ok:
            return False, candidate_s, reason
        self.trail_corner_spin_done_v6_11[robot_id].add(key)
        self.get_logger().warning(
            'F2 V6.11 PATH-SPIN COMPLETE | '
            f'robot={robot_id} | event=SHARP_TRAIL_TURN | corner_s={corner_s:.2f}m'
        )
        return True, candidate_s, ''

    def _trail_next_target_v6_11(
        self, robot_id: str, index: int, force: bool = False
    ) -> Tuple[Optional[PoseStamped], float, str]:
        current = self._robot_pose(robot_id)
        if current is None:
            return None, 0.0, f'no live pose for {robot_id}'
        current_s, lateral, _ = self._trail_project_progress_v6_11(current)
        with self.lock:
            leader_s = self.trail_length_m_v6_11
            spacing = float(self.spacing_m)
        ideal_s = max(0.0, leader_s - spacing * index)
        candidate_s = min(
            leader_s,
            ideal_s + self.trail_target_lookahead_m_v6_11,
            current_s + self.trail_max_segment_m_v6_11,
        )
        if not force and candidate_s - current_s < self.trail_min_target_advance_m_v6_11:
            return None, candidate_s, 'waiting for leader trail to advance'
        ok, reason = self._trail_maybe_spin_entry_v6_11(robot_id, current_s)
        if not ok:
            return None, candidate_s, reason
        ok, bounded_s, corner_reason = self._trail_handle_corner_spin_v6_11(
            robot_id, current_s, candidate_s
        )
        if not ok:
            return None, candidate_s, corner_reason
        candidate_s = bounded_s
        pose = self._trail_pose_at_s_v6_11(candidate_s)
        if pose is None:
            return None, candidate_s, 'master trail target unavailable'
        if corner_reason:
            incoming = self._trail_heading_at_s_v6_11(
                max(0.0, candidate_s - self.trail_turn_window_m_v6_11)
            )
            if incoming is not None:
                pose.orientation = self._quaternion_from_yaw(incoming)
        self.get_logger().info(
            'F2 V6.11 TRAIL BREADCRUMB | '
            f'robot={robot_id} | index={index} | current_s={current_s:.2f}m | '
            f'leader_s={leader_s:.2f}m | ideal_s={ideal_s:.2f}m | '
            f'target_s={candidate_s:.2f}m | lateral={lateral:.2f}m | '
            f'mode={corner_reason or "NORMAL"}'
        )
        return self._stamped(pose), candidate_s, ''

    def _trail_dispatch_next_goal_v6_11(
        self, robot_id: str, index: int, force: bool = False
    ) -> Tuple[bool, str]:
        with self.lock:
            ticket = self.current_tickets.get(robot_id)
            view = self.robots.get(robot_id)
            state = self._navigation_state_token(view.navigation_state) if view else 'UNKNOWN'
        if ticket is not None and not ticket.result_event.is_set():
            return True, 'existing trail breadcrumb still active'
        if state in self.follower_update_skip_navigation_states:
            return True, f'router state {state} temporarily owns robot'
        if state in {'NAVIGATING', 'SENDING', 'CANCELING'} and ticket is None:
            return True, f'external/router action still active ({state})'
        target, target_s, reason = self._trail_next_target_v6_11(robot_id, index, force)
        if target is None:
            if reason.startswith('no live pose'):
                return False, reason
            return True, reason
        self.trail_target_sequence_v6_11[robot_id] += 1
        sequence = self.trail_target_sequence_v6_11[robot_id]
        self._record_target(robot_id, target)
        ticket = self._send_goal(
            robot_id, target, f'trail_breadcrumb_{index}_{sequence}'
        )
        if not self._wait_for_acceptance(ticket):
            return False, ticket.error or f'{robot_id} trail breadcrumb was rejected'
        with self.lock:
            self.trail_target_s_v6_11[robot_id] = target_s
        return True, 'trail breadcrumb accepted'

    def _release_ready_trail_followers_v6_11(self, release_distance: float) -> None:
        with self.lock:
            order = list(self.ordered_robots)
            released = set(self.released_followers)
            trail_length = self.trail_length_m_v6_11
        for index in range(1, len(order)):
            follower_id = order[index]
            if follower_id in released:
                continue
            if index > 1 and order[index - 1] not in released:
                break
            if index == 1:
                progress = trail_length
            else:
                predecessor = self._robot_pose(order[index - 1])
                if predecessor is None:
                    break
                progress, _, _ = self._trail_project_progress_v6_11(predecessor)
            if progress < release_distance:
                break
            ok, reason = self._trail_dispatch_next_goal_v6_11(
                follower_id, index, force=True
            )
            if not ok:
                raise RuntimeError(reason)
            with self.lock:
                self.released_followers.add(follower_id)
                released.add(follower_id)
                self.phase = f'TRAIL_DEPARTING_{follower_id.upper()}'
                self.detail = (
                    f'{follower_id} entered Robot 1 master trail behind '
                    f'{order[index - 1]}; all released robots now use one trail lineage'
                )
            self.get_logger().warning(
                'F2 V6.11 TRAIL FOLLOWER RELEASED | '
                f'robot={follower_id} | index={index} | progress={progress:.2f}m | '
                f'release={release_distance:.2f}m'
            )
            self._publish_status()

    def _update_trail_followers_v6_11(
        self, force: bool, excluded: Set[str]
    ) -> None:
        with self.lock:
            order = list(self.ordered_robots)
            released = set(self.released_followers)
        for index in range(1, len(order)):
            follower_id = order[index]
            if follower_id not in released or follower_id in excluded:
                continue
            ok, reason = self._trail_dispatch_next_goal_v6_11(
                follower_id, index, force=force
            )
            if not ok:
                raise RuntimeError(reason)

    def _update_trail_velocity_governor_v6_11(self) -> None:
        if not self.sequential_spacing_governor_enabled:
            return
        with self.lock:
            order = list(self.ordered_robots)
            released = set(self.released_followers)
            spacing = float(self.spacing_m)
            leader_s = self.trail_length_m_v6_11
        if not order:
            return
        active_order = [order[0]]
        for follower_id in order[1:]:
            if follower_id not in released:
                break
            active_order.append(follower_id)
        desired = {robot_id: 100.0 for robot_id in order}
        if len(active_order) <= 1:
            self._publish_sequential_speed_limits(desired)
            return
        progress = {active_order[0]: leader_s}
        lateral = {active_order[0]: 0.0}
        for robot_id in active_order[1:]:
            pose = self._robot_pose(robot_id)
            if pose is None:
                return
            s_value, lat, _ = self._trail_project_progress_v6_11(pose)
            progress[robot_id] = s_value
            lateral[robot_id] = lat
        scores: Dict[str, float] = {active_order[0]: 0.0}
        pair_details = []
        severe = False
        for index in range(1, len(active_order)):
            predecessor = active_order[index - 1]
            follower = active_order[index]
            gap = progress[predecessor] - progress[follower]
            lat = max(lateral[predecessor], lateral[follower])
            relax = min(1.0, max(0.0, lat / self.trail_lateral_relax_m_v6_11))
            deadband = (
                self.trail_strict_deadband_m_v6_11
                + relax * (self.trail_relaxed_deadband_m_v6_11 - self.trail_strict_deadband_m_v6_11)
            )
            error = gap - spacing
            if abs(error) <= deadband:
                delta = 0.0
            else:
                magnitude = min(
                    self.trail_max_relative_speed_delta_percent_v6_11,
                    (abs(error) - deadband) * self.trail_relative_speed_gain_percent_per_m_v6_11,
                )
                delta = math.copysign(magnitude, error)
            if error >= self.trail_severe_gap_error_m_v6_11:
                severe = True
            scores[follower] = scores[predecessor] + delta
            pair_details.append((predecessor, follower, gap, error, lat, deadband, delta))
        max_score = max(scores.values())
        min_score = min(scores.values())
        score_range = max_score - min_score
        floor = (
            self.trail_severe_speed_floor_percent_v6_11
            if severe else self.sequential_min_speed_percent
        )
        span = 100.0 - floor
        scale = 1.0 if score_range <= span or score_range <= 1e-6 else span / score_range
        for robot_id in active_order:
            desired[robot_id] = min(
                100.0, max(floor, 100.0 - (max_score - scores[robot_id]) * scale)
            )
        now = time.monotonic()
        if now - self.trail_last_velocity_log_wall_v6_11 >= self.trail_velocity_log_interval_sec_v6_11:
            self.trail_last_velocity_log_wall_v6_11 = now
            detail = ' | '.join(
                f'{pre}->{fol}:gap_s={gap:.2f}m,err={err:+.2f}m,lat={lat:.2f}m,db={db:.2f}m,dv={dv:+.0f}%'
                for pre, fol, gap, err, lat, db, dv in pair_details
            )
            targets = ','.join(f'{rid}={desired[rid]:.0f}%' for rid in active_order)
            self.get_logger().info(
                'F2 V6.11 TRAIL VELOCITY COORDINATION | '
                f'leader_s={leader_s:.2f}m | spacing={spacing:.2f}m | severe={severe} | '
                f'{detail} | targets={targets}'
            )
        self._publish_sequential_speed_limits(desired)

    def _trail_final_pose_accepted_v6_11(
        self, robot_id: str, target: PoseStamped
    ) -> Tuple[bool, float, float]:
        actual = self._robot_pose(robot_id)
        if actual is None:
            return False, math.inf, math.inf
        pos_err, yaw_err = self._pose_errors(actual, target.pose)
        return (
            pos_err <= self.trail_final_position_accept_m_v6_11
            and yaw_err <= self.trail_final_yaw_accept_rad_v6_11,
            pos_err,
            yaw_err,
        )

    def _run_trail_finalization_v6_11(
        self, leader: str, order: List[str], spacing: float
    ) -> bool:
        """Settle followers into their exact arc-length slots on the master trail.

        V6.11 deliberately does NOT cancel cruise and send one long independent
        final NavigateToPose. Each follower keeps consuming short, stable trail
        breadcrumbs until it reaches S_goal-spacing (Robot 2) or
        S_goal-2*spacing (Robot 3). This prevents finalization from abandoning the
        ant/penguin-line route lineage that cruise just established.
        """
        with self.lock:
            final_s = self.trail_length_m_v6_11
        required = spacing * max(0, len(order) - 1) + 0.05
        if final_s < required:
            return False

        followers = order[1:]
        final_target_s: Dict[str, float] = {}
        final_targets: Dict[str, PoseStamped] = {}
        for index, robot_id in enumerate(followers, start=1):
            target_s = max(0.0, final_s - spacing * index)
            target_pose = self._trail_pose_at_s_v6_11(target_s)
            if target_pose is None:
                self._fail_mission(f'no V6.11 trail final target for {robot_id}')
                return True
            final_target_s[robot_id] = target_s
            final_targets[robot_id] = self._stamped(target_pose)

        with self.lock:
            self.trail_final_targets_v6_11 = {
                rid: self._copy_pose_stamped(target)
                for rid, target in final_targets.items()
            }

        self._set_phase(
            'TRAIL_FINAL_SETTLE',
            (
                'Leader stopped; Robot 2 and Robot 3 keep consuming the SAME '
                'master trail until their exact arc-length slots are reached'
            ),
        )
        self.get_logger().warning(
            'F2 V6.11 TRAIL FINAL SETTLE START | '
            f'leader_s={final_s:.2f}m | spacing={spacing:.2f}m | '
            + ' | '.join(
                f'{rid}_target_s={final_target_s[rid]:.2f}m'
                for rid in followers
            )
        )

        # Do not force-cancel an active, valid breadcrumb at the transition. It is
        # already on the authoritative trail. Once it terminates, the next local
        # breadcrumb is bounded so it cannot pass the final slot.
        deadline = time.monotonic() + self.trail_final_timeout_sec_v6_11
        completed: Set[str] = set()
        corrections: Dict[str, int] = {robot_id: 0 for robot_id in followers}

        while time.monotonic() < deadline and not self.cancel_event.is_set():
            if not self._movement_is_held():
                self._update_trail_velocity_governor_v6_11()

            for index, robot_id in enumerate(followers, start=1):
                if robot_id in completed:
                    continue
                target = final_targets[robot_id]
                target_s = final_target_s[robot_id]
                accepted, pos_err, yaw_err = self._trail_final_pose_accepted_v6_11(
                    robot_id, target
                )
                if accepted:
                    completed.add(robot_id)
                    self.get_logger().warning(
                        'F2 V6.11 TRAIL FINAL SLOT VERIFIED | '
                        f'robot={robot_id} | target_s={target_s:.2f}m | '
                        f'position_error={pos_err:.3f}m | yaw_error={yaw_err:.3f}rad'
                    )
                    continue

                with self.lock:
                    ticket = self.current_tickets.get(robot_id)
                    view = self.robots.get(robot_id)
                    router_state = (
                        self._navigation_state_token(view.navigation_state)
                        if view is not None else 'UNKNOWN'
                    )
                if ticket is not None and not ticket.result_event.is_set():
                    continue
                if router_state in self.follower_update_skip_navigation_states:
                    continue
                if router_state in {'NAVIGATING', 'SENDING', 'CANCELING'}:
                    continue

                actual = self._robot_pose(robot_id)
                if actual is None:
                    self._fail_mission(
                        f'{robot_id} lost live pose during V6.11 trail final settle'
                    )
                    return True
                current_s, lateral, _ = self._trail_project_progress_v6_11(actual)
                remaining_s = target_s - current_s

                # If the follower is still materially before its final slot, give
                # it another bounded breadcrumb ON the master trail. Sharp-corner
                # spin remains path-event driven through _trail_handle_corner_spin.
                if remaining_s > self.trail_min_target_advance_m_v6_11:
                    candidate_s = min(
                        target_s,
                        current_s + self.trail_max_segment_m_v6_11,
                    )
                    ok, bounded_s, corner_reason = self._trail_handle_corner_spin_v6_11(
                        robot_id, current_s, candidate_s
                    )
                    if not ok:
                        self._fail_mission(corner_reason)
                        return True
                    pose = self._trail_pose_at_s_v6_11(bounded_s)
                    if pose is None:
                        self._fail_mission(
                            f'{robot_id} lost V6.11 trail geometry during final settle'
                        )
                        return True
                    if corner_reason:
                        incoming = self._trail_heading_at_s_v6_11(
                            max(0.0, bounded_s - self.trail_turn_window_m_v6_11)
                        )
                        if incoming is not None:
                            pose.orientation = self._quaternion_from_yaw(incoming)
                    breadcrumb = self._stamped(pose)
                    self.get_logger().info(
                        'F2 V6.11 TRAIL FINAL BREADCRUMB | '
                        f'robot={robot_id} | current_s={current_s:.2f}m | '
                        f'target_s={target_s:.2f}m | next_s={bounded_s:.2f}m | '
                        f'lateral={lateral:.2f}m | mode={corner_reason or "NORMAL"}'
                    )
                    self._record_target(robot_id, breadcrumb)
                    new_ticket = self._send_goal(
                        robot_id,
                        breadcrumb,
                        f'trail_final_breadcrumb_{index}_{corrections[robot_id]}',
                    )
                    if not self._wait_for_acceptance(new_ticket):
                        self._fail_mission(
                            new_ticket.error
                            or f'{robot_id} trail-final breadcrumb was rejected'
                        )
                        return True
                    continue

                # We are at/near the correct arc-length station. First correct yaw
                # in place if position is already within the Fleet tolerance.
                if (
                    pos_err <= self.trail_final_position_accept_m_v6_11
                    and yaw_err > self.trail_final_yaw_accept_rad_v6_11
                ):
                    desired_yaw = self._yaw_from_quaternion(target.pose.orientation)
                    ok, reason = self._execute_heading_alignment(
                        robot_id,
                        desired_yaw,
                        'trail_final_heading',
                        f'TRAIL_FINAL_{robot_id.upper()}_HEADING',
                    )
                    if not ok:
                        self._fail_mission(reason)
                        return True
                    continue

                # If the final slot itself is genuinely behind the robot after an
                # overshoot, this is one of the user's intended Spin cases. It is
                # NOT the old V6.10 automatic pre-spin for every follower target.
                if remaining_s < -self.trail_min_target_advance_m_v6_11:
                    dx = float(target.pose.position.x) - float(actual.position.x)
                    dy = float(target.pose.position.y) - float(actual.position.y)
                    if math.hypot(dx, dy) > 0.12:
                        desired_heading = math.atan2(dy, dx)
                        turn = abs(self._angle_difference(
                            desired_heading,
                            self._yaw_from_quaternion(actual.orientation),
                        ))
                        if (
                            self.trail_spin_enabled_v6_11
                            and turn >= self.trail_entry_behind_turn_rad_v6_11
                        ):
                            self._trail_group_pace_for_spin_v6_11(robot_id)
                            self.get_logger().warning(
                                'F2 V6.11 PATH-SPIN START | '
                                f'robot={robot_id} | event=FINAL_GOAL_DIRECTLY_BEHIND | '
                                f'turn={turn:.3f}rad'
                            )
                            ok, reason = self._execute_heading_alignment(
                                robot_id,
                                desired_heading,
                                'trail_final_goal_behind',
                                f'TRAIL_FINAL_{robot_id.upper()}_GOAL_BEHIND_SPIN',
                            )
                            if not ok:
                                self._fail_mission(reason)
                                return True
                            self.get_logger().warning(
                                'F2 V6.11 PATH-SPIN COMPLETE | '
                                f'robot={robot_id} | event=FINAL_GOAL_DIRECTLY_BEHIND'
                            )

                if corrections[robot_id] >= self.trail_final_corrections_v6_11:
                    self._fail_mission(
                        f'{robot_id} trail final slot not met after bounded trail '
                        f'settle; position_error={pos_err:.3f}m '
                        f'(limit={self.trail_final_position_accept_m_v6_11:.3f}m), '
                        f'yaw_error={yaw_err:.3f}rad '
                        f'(limit={self.trail_final_yaw_accept_rad_v6_11:.3f}rad)'
                    )
                    return True

                corrections[robot_id] += 1
                self.get_logger().warning(
                    'F2 V6.11 TRAIL FINAL CORRECTION | '
                    f'robot={robot_id} | attempt={corrections[robot_id]}/'
                    f'{self.trail_final_corrections_v6_11} | '
                    f'position_error={pos_err:.3f}m | yaw_error={yaw_err:.3f}rad | '
                    'correction remains on the master-trail final slot'
                )
                self._record_target(robot_id, target)
                new_ticket = self._send_goal(
                    robot_id,
                    target,
                    f'trail_final_correction_{corrections[robot_id]}',
                )
                if not self._wait_for_acceptance(new_ticket):
                    self._fail_mission(
                        new_ticket.error or f'{robot_id} trail correction rejected'
                    )
                    return True

            if len(completed) == len(followers):
                self._complete_trail_success_v6_11(leader)
                return True

            self._synchronize_holds()
            time.sleep(self.control_period)

        if self.cancel_event.is_set():
            self._cancel_mission('fleet cancel received during V6.11 trail final settling')
        else:
            self._fail_mission('V6.11 trail final settling timed out')
        return True

    def _complete_trail_success_v6_11(self, leader: str) -> None:
        self._clear_finalization_hold()
        self._reset_coupled_speed_limits()
        drain_ok, drain_reason = self._drain_terminal_router_ownership()
        if not drain_ok:
            self._fail_mission(drain_reason)
            return
        with self.lock:
            self.coupled_mode_active = False
            self.mission_terminalized = True
            self.phase = 'SUCCEEDED'
            self.detail = (
                'Leader and followers completed one shared leader trail at equal path-distance spacing'
            )
            self.completed_wall = time.monotonic()
            self.active = False
            self.active_goal_robots.clear()
            self.current_tickets.clear()
            self.route_style_paused_tickets.clear()
            self.route_style_pause_failures.clear()
            self.fleet_front_pause_active = False
            self.fleet_front_resume_clear_since_wall = None
            self._reset_coordinated_pause_resume_state_locked()
            self.paused_by_f2.clear()
            self.predictive_acquisition_hold_robots_v6_12_2.clear()
            self.predictive_acquisition_hold_reason_v6_12_2 = ''
            self.retry_hold_active = False
            self.retry_hold_reason = ''
            self.retry_hold_robot = ''
            self.finalization_hold_active = False
            self.finalization_active_robot = ''
            self.finalization_hold_reason = ''
            self.finalization_stage = ''
            self.finalization_continuation_robots.clear()
            self.finalization_handoff_heading = None
            self.finalization_handoff_release_distance = 0.0
            self.finalization_handoff_ready = False
            self.strict_finalization_stage_active = False
        self.get_logger().info(
            f'F2 V6.11 TRAIL CONVOY SUCCEEDED | mission={self.mission_id} | leader={leader} | '
            f'trail_length={self.trail_length_m_v6_11:.2f}m | spacing={self.spacing_m:.2f}m'
        )
        self._release_fleet_ownership()
        self._publish_status()

    def _initialize_coupled_column(
        self,
        order: List[str],
        initial_poses: Dict[str, Pose],
        leader_goal: Pose,
    ) -> None:
        leader_id = order[0]
        leader_pose = initial_poses[leader_id]
        dx_goal = float(leader_goal.position.x) - float(leader_pose.position.x)
        dy_goal = float(leader_goal.position.y) - float(leader_pose.position.y)
        if math.hypot(dx_goal, dy_goal) >= self.motion_heading_distance_m:
            heading = math.atan2(dy_goal, dx_goal)
        else:
            heading = self._yaw_from_quaternion(leader_goal.orientation)

        c = math.cos(heading)
        sn = math.sin(heading)
        offsets: Dict[str, Tuple[float, float]] = {}
        for follower_id in order[1:]:
            pose = initial_poses[follower_id]
            dx = float(pose.position.x) - float(leader_pose.position.x)
            dy = float(pose.position.y) - float(leader_pose.position.y)
            longitudinal = dx * c + dy * sn
            lateral = -dx * sn + dy * c
            offsets[follower_id] = (longitudinal, lateral)

        with self.lock:
            self.coupled_mode_active = True
            self.coupled_initial_heading = heading
            self.coupled_initial_offsets = offsets
            self.coupled_leader_trajectory = [(0.0, self._copy_pose(leader_pose))]
            self.coupled_trajectory_length_m = 0.0
            self.coupled_acquisition_progress = 0.0

        self._publish_coupled_speed_limits(
            {robot_id: 100.0 for robot_id in order},
            force=True,
        )

    def _dispatch_coupled_followers(self) -> Tuple[bool, str]:
        with self.lock:
            order = list(self.ordered_robots)
        leader_pose = self._robot_pose(order[0])
        if leader_pose is None:
            return False, 'coupled departure has no live leader pose'
        self._record_coupled_leader_pose(leader_pose, force=True)

        tickets: List[GoalTicket] = []
        followers: List[str] = []
        for index, follower_id in enumerate(order[1:], start=1):
            target_pose = self._coupled_target_pose(
                follower_id,
                index,
                leader_pose,
            )
            target = self._stamped(target_pose)
            self._record_target(follower_id, target)
            tickets.append(
                self._send_goal(
                    follower_id,
                    target,
                    f'coupled_acquire_{index}',
                )
            )
            followers.append(follower_id)

        for ticket in tickets:
            if not self._wait_for_acceptance(ticket):
                return False, (
                    ticket.error
                    or f'{ticket.robot_id} coupled departure goal was rejected'
                )

        with self.lock:
            self.released_followers.update(followers)
            self.phase = 'COUPLED_CRUISE'
            self.detail = (
                'Leader and all followers own live front actions; rolling offsets '
                'are converging into one leader-trajectory column'
            )
        self.get_logger().info(
            'F2 COUPLED FOLLOWERS DISPATCHED | '
            f'followers={followers} | preview={self.coupled_initial_preview_m:.2f}m | '
            'all Fleet robots now own active Nav2 front actions.'
        )
        self._publish_status()
        return True, ''

    def _record_coupled_leader_pose(
        self,
        pose: Pose,
        force: bool = False,
    ) -> None:
        with self.lock:
            if not self.coupled_mode_active:
                return
            history = self.coupled_leader_trajectory
            if not history:
                self.coupled_leader_trajectory = [(0.0, self._copy_pose(pose))]
                self.coupled_trajectory_length_m = 0.0
                return
            last_arc, last_pose = history[-1]
            delta = self._distance(last_pose, pose)
            if not force and delta < self.coupled_trajectory_sample_distance_m:
                return
            if delta <= 1e-6:
                if force:
                    history[-1] = (last_arc, self._copy_pose(pose))
                return
            new_arc = last_arc + delta
            history.append((new_arc, self._copy_pose(pose)))
            self.coupled_trajectory_length_m = new_arc
            self.coupled_acquisition_progress = min(
                1.0,
                new_arc / max(0.01, self.coupled_acquisition_distance_m),
            )
            # A long mission does not need an unbounded path history. Keep enough
            # trailing geometry for every configured robot plus acquisition blend.
            keep_behind = max(
                self.coupled_acquisition_distance_m + self.spacing_m * len(self.robot_ids),
                self.spacing_m * len(self.robot_ids) + 2.0,
            )
            minimum_arc = max(0.0, new_arc - keep_behind)
            if len(history) > 4:
                first_keep = 0
                for idx, (arc, _) in enumerate(history):
                    if arc >= minimum_arc:
                        first_keep = max(0, idx - 1)
                        break
                if first_keep > 0:
                    self.coupled_leader_trajectory = history[first_keep:]

    def _coupled_motion_heading(self, leader_pose: Pose) -> float:
        with self.lock:
            history = list(self.coupled_leader_trajectory[-3:])
            fallback = self.coupled_initial_heading
        if len(history) >= 2:
            p0 = history[-2][1]
            p1 = history[-1][1]
            dx = float(p1.position.x) - float(p0.position.x)
            dy = float(p1.position.y) - float(p0.position.y)
            if math.hypot(dx, dy) >= self.motion_heading_distance_m:
                return math.atan2(dy, dx)
        pose_yaw = self._yaw_from_quaternion(leader_pose.orientation)
        if math.isfinite(pose_yaw):
            return pose_yaw
        return fallback

    def _trajectory_pose_behind(self, distance_behind: float) -> Optional[Pose]:
        with self.lock:
            history = [
                (arc, self._copy_pose(pose))
                for arc, pose in self.coupled_leader_trajectory
            ]
        if len(history) < 2:
            return None
        current_arc = history[-1][0]
        target_arc = current_arc - max(0.0, distance_behind)
        if target_arc < history[0][0]:
            return None
        for index in range(1, len(history)):
            arc0, pose0 = history[index - 1]
            arc1, pose1 = history[index]
            if target_arc > arc1:
                continue
            span = max(1e-6, arc1 - arc0)
            ratio = min(1.0, max(0.0, (target_arc - arc0) / span))
            target = Pose()
            target.position.x = (
                float(pose0.position.x)
                + ratio * (float(pose1.position.x) - float(pose0.position.x))
            )
            target.position.y = (
                float(pose0.position.y)
                + ratio * (float(pose1.position.y) - float(pose0.position.y))
            )
            target.position.z = 0.0
            dx = float(pose1.position.x) - float(pose0.position.x)
            dy = float(pose1.position.y) - float(pose0.position.y)
            if math.hypot(dx, dy) >= 0.01:
                yaw = math.atan2(dy, dx)
            else:
                yaw = self._yaw_from_quaternion(pose1.orientation)
            target.orientation = self._quaternion_from_yaw(yaw)
            return target
        return self._copy_pose(history[-1][1])

    def _blend_pose(self, first: Pose, second: Pose, weight: float) -> Pose:
        weight = min(1.0, max(0.0, weight))
        result = Pose()
        result.position.x = (
            (1.0 - weight) * float(first.position.x)
            + weight * float(second.position.x)
        )
        result.position.y = (
            (1.0 - weight) * float(first.position.y)
            + weight * float(second.position.y)
        )
        result.position.z = 0.0
        yaw0 = self._yaw_from_quaternion(first.orientation)
        yaw1 = self._yaw_from_quaternion(second.orientation)
        yaw = yaw0 + weight * self._angle_difference(yaw1, yaw0)
        result.orientation = self._quaternion_from_yaw(yaw)
        return result

    def _coupled_target_pose(
        self,
        follower_id: str,
        follower_index: int,
        leader_pose: Pose,
    ) -> Pose:
        with self.lock:
            progress_m = self.coupled_trajectory_length_m
            initial_offset = self.coupled_initial_offsets.get(
                follower_id,
                (-self.spacing_m * follower_index, 0.0),
            )
            spacing = float(self.spacing_m)
        alpha = min(
            1.0,
            max(0.0, progress_m / max(0.01, self.coupled_acquisition_distance_m)),
        )
        # Smoothstep avoids a lateral jerk when acquisition starts/ends.
        smooth = alpha * alpha * (3.0 - 2.0 * alpha)
        heading = self._coupled_motion_heading(leader_pose)
        initial_longitudinal, initial_lateral = initial_offset
        desired_longitudinal = -spacing * follower_index
        longitudinal = (
            (1.0 - smooth) * initial_longitudinal
            + smooth * desired_longitudinal
            + self.coupled_initial_preview_m * (1.0 - smooth)
        )
        lateral = (1.0 - smooth) * initial_lateral
        c = math.cos(heading)
        sn = math.sin(heading)
        acquisition = Pose()
        acquisition.position.x = (
            float(leader_pose.position.x) + longitudinal * c - lateral * sn
        )
        acquisition.position.y = (
            float(leader_pose.position.y) + longitudinal * sn + lateral * c
        )
        acquisition.position.z = 0.0
        acquisition.orientation = self._quaternion_from_yaw(heading)

        lag_distance = spacing * follower_index
        path_target = self._trajectory_pose_behind(lag_distance)
        if path_target is None:
            return acquisition
        # Once enough leader path exists for this follower, transition from the
        # spawn-preserving acquisition geometry to the exact lagged trajectory.
        blend_window = max(0.35, self.coupled_acquisition_distance_m - lag_distance)
        path_weight = min(
            1.0,
            max(0.0, (progress_m - lag_distance) / blend_window),
        )
        return self._blend_pose(acquisition, path_target, path_weight)

    def _coupled_target_needs_update(
        self,
        robot_id: str,
        target: PoseStamped,
    ) -> bool:
        with self.lock:
            previous = self.last_targets.get(robot_id)
            elapsed = time.monotonic() - self.last_target_sent_wall[robot_id]
        if previous is None:
            return True
        if elapsed < self.coupled_update_min_interval_sec:
            return False
        distance = self._distance(previous.pose, target.pose)
        yaw_error = abs(
            self._angle_difference(
                self._yaw_from_quaternion(previous.pose.orientation),
                self._yaw_from_quaternion(target.pose.orientation),
            )
        )
        return (
            distance >= self.coupled_update_distance_m
            or yaw_error >= self.coupled_update_yaw_rad
        )

    def _update_coupled_followers(
        self,
        force: bool,
        excluded: Set[str],
    ) -> None:
        with self.lock:
            order = list(self.ordered_robots)
            released = set(self.released_followers)
        leader_pose = self._robot_pose(order[0]) if order else None
        if leader_pose is None:
            return
        self._record_coupled_leader_pose(leader_pose)

        updates_sent = 0
        for index, follower_id in enumerate(order[1:], start=1):
            if updates_sent >= self.coupled_updates_per_cycle:
                break
            if follower_id not in released or follower_id in excluded:
                continue
            with self.lock:
                follower_view = self.robots.get(follower_id)
                follower_state = (
                    self._navigation_state_token(follower_view.navigation_state)
                    if follower_view is not None
                    else 'UNKNOWN'
                )
                guard_until = self.follower_update_guard_until.get(follower_id, 0.0)
            if not force and time.monotonic() < guard_until:
                continue
            if (
                not force
                and follower_state in self.follower_update_skip_navigation_states
            ):
                continue
            target_pose = self._coupled_target_pose(
                follower_id,
                index,
                leader_pose,
            )
            target = self._stamped(target_pose)
            if not force and not self._coupled_target_needs_update(
                follower_id, target
            ):
                continue
            self._record_target(follower_id, target)
            self._send_goal(
                follower_id,
                target,
                f'coupled_follow_leader_path_{index}',
            )
            updates_sent += 1

    def _speed_percent_for_gap_error(self, error_m: float) -> float:
        if error_m <= self.coupled_spacing_deadband_m:
            return 100.0
        span = max(
            0.05,
            self.coupled_spacing_hard_error_m - self.coupled_spacing_deadband_m,
        )
        ratio = min(
            1.0,
            max(0.0, (error_m - self.coupled_spacing_deadband_m) / span),
        )
        return 100.0 - ratio * (100.0 - self.coupled_min_speed_percent)

    def _publish_coupled_speed_limits(
        self,
        desired: Dict[str, float],
        force: bool = False,
    ) -> None:
        if not self.coupled_spacing_governor_enabled:
            return
        changed: Dict[str, float] = {}
        for robot_id, publisher in self.coupled_speed_limit_publishers.items():
            percent = min(100.0, max(0.0, float(desired.get(robot_id, 100.0))))
            with self.lock:
                previous = self.coupled_last_speed_percent.get(robot_id, 100.0)
            if not force and abs(percent - previous) < 2.0:
                continue
            message = SpeedLimit()
            message.header.stamp = self.get_clock().now().to_msg()
            message.percentage = True
            message.speed_limit = percent
            publisher.publish(message)
            with self.lock:
                self.coupled_last_speed_percent[robot_id] = percent
            changed[robot_id] = percent
        if changed:
            now = time.monotonic()
            with self.lock:
                should_log = force or (now - self.coupled_last_speed_log_wall >= 1.0)
                if should_log:
                    self.coupled_last_speed_log_wall = now
            if should_log:
                self.get_logger().info(
                    'F2 COUPLED SPACING SPEED LIMIT | '
                    + ' | '.join(
                        f'{robot_id}={percent:.0f}%'
                        for robot_id, percent in sorted(changed.items())
                    )
                )

    def _update_coupled_spacing_governor(self) -> None:
        if not self.coupled_spacing_governor_enabled:
            return
        with self.lock:
            if not self.coupled_mode_active:
                return
            order = list(self.ordered_robots)
            spacing = float(self.spacing_m)
            acquisition_progress = float(self.coupled_acquisition_progress)
        if acquisition_progress < self.coupled_spacing_governor_start_fraction:
            self._publish_coupled_speed_limits(
                {robot_id: 100.0 for robot_id in order}
            )
            return
        poses: Dict[str, Pose] = {}
        for robot_id in order:
            pose = self._robot_pose(robot_id)
            if pose is None:
                return
            poses[robot_id] = pose
        desired = {robot_id: 100.0 for robot_id in order}
        for index in range(1, len(order)):
            predecessor = order[index - 1]
            follower = order[index]
            gap = self._distance(poses[predecessor], poses[follower])
            error = gap - spacing
            if error > self.coupled_spacing_deadband_m:
                desired[predecessor] = min(
                    desired[predecessor],
                    self._speed_percent_for_gap_error(error),
                )
            elif error < -self.coupled_spacing_deadband_m:
                desired[follower] = min(
                    desired[follower],
                    self._speed_percent_for_gap_error(-error),
                )
        self._publish_coupled_speed_limits(desired)

    def _sequential_speed_percent_for_gap_error(self, error_m: float) -> float:
        if error_m <= self.sequential_spacing_deadband_m:
            return 100.0
        span = max(
            0.05,
            self.sequential_spacing_hard_error_m
            - self.sequential_spacing_deadband_m,
        )
        ratio = min(
            1.0,
            max(
                0.0,
                (error_m - self.sequential_spacing_deadband_m) / span,
            ),
        )
        return 100.0 - ratio * (100.0 - self.sequential_min_speed_percent)

    def _publish_sequential_speed_limits(
        self,
        desired: Dict[str, float],
        force: bool = False,
    ) -> None:
        if not self.sequential_spacing_governor_enabled:
            return
        now = time.monotonic()
        changed: Dict[str, float] = {}
        for robot_id, publisher in self.coupled_speed_limit_publishers.items():
            target = min(100.0, max(0.0, float(desired.get(robot_id, 100.0))))
            with self.lock:
                previous = self.coupled_last_speed_percent.get(robot_id, 100.0)
                previous_wall = self.sequential_last_speed_update_wall.get(
                    robot_id, now
                )
            if force:
                percent = target
            else:
                elapsed = max(0.0, now - previous_wall)
                max_delta = self.sequential_speed_slew_percent_per_sec * elapsed
                delta = min(max_delta, max(-max_delta, target - previous))
                percent = previous + delta
            percent = min(100.0, max(0.0, percent))
            with self.lock:
                self.sequential_last_speed_update_wall[robot_id] = now
            if not force and abs(percent - previous) < 1.0:
                continue
            message = SpeedLimit()
            message.header.stamp = self.get_clock().now().to_msg()
            message.percentage = True
            message.speed_limit = percent
            publisher.publish(message)
            with self.lock:
                self.coupled_last_speed_percent[robot_id] = percent
            changed[robot_id] = percent
        if changed:
            with self.lock:
                should_log = force or (
                    now - self.sequential_last_speed_log_wall >= 1.0
                )
                if should_log:
                    self.sequential_last_speed_log_wall = now
            if should_log:
                self.get_logger().info(
                    'F2 SEQUENTIAL SPACING SPEED LIMIT | '
                    + ' | '.join(
                        f'{robot_id}={percent:.0f}%'
                        for robot_id, percent in sorted(changed.items())
                    )
                )

    @staticmethod
    def _v6_9_relaxation_score(value: float, strict_until: float, relaxed_at: float) -> float:
        if value <= strict_until:
            return 1.0
        if value >= relaxed_at:
            return 0.0
        span = max(1e-6, relaxed_at - strict_until)
        return 1.0 - (value - strict_until) / span

    def _v6_9_pair_geometry(
        self,
        predecessor: Pose,
        follower: Pose,
    ) -> Tuple[float, float, float, float, float]:
        """Return projected gap, Euclidean gap, lateral error, heading error, strictness.

        V6.10 keeps the useful path-heading projection in aligned geometry but
        never lets a negative/misleading projection hide a physically large gap.
        """
        heading = self._yaw_from_quaternion(predecessor.orientation)
        follower_heading = self._yaw_from_quaternion(follower.orientation)
        dx = float(follower.position.x) - float(predecessor.position.x)
        dy = float(follower.position.y) - float(predecessor.position.y)
        euclidean_gap = math.hypot(dx, dy)
        forward_projection = dx * math.cos(heading) + dy * math.sin(heading)
        lateral_projection = -dx * math.sin(heading) + dy * math.cos(heading)
        longitudinal_gap = -forward_projection
        lateral_error = abs(lateral_projection)
        heading_error = abs(self._angle_difference(follower_heading, heading))

        lateral_score = self._v6_9_relaxation_score(
            lateral_error,
            self.formation_lateral_relax_start_m_v6_9,
            self.formation_lateral_relax_full_m_v6_9,
        )
        heading_score = self._v6_9_relaxation_score(
            heading_error,
            self.formation_heading_relax_start_rad_v6_9,
            self.formation_heading_relax_full_rad_v6_9,
        )
        strictness = min(lateral_score, heading_score)
        return (
            longitudinal_gap,
            euclidean_gap,
            lateral_error,
            heading_error,
            strictness,
        )

    def _v6_10_effective_pair_gap(
        self,
        longitudinal_gap: float,
        euclidean_gap: float,
        strictness: float,
    ) -> float:
        """Blend projected and physical separation without sign inversion."""
        q = min(1.0, max(0.0, float(strictness)))
        projected = max(0.0, float(longitudinal_gap))
        physical = max(0.0, float(euclidean_gap))
        return q * projected + (1.0 - q) * physical

    def _v6_10_pair_target_spacing(
        self,
        spacing: float,
        strictness: float,
    ) -> float:
        q = min(1.0, max(0.0, float(strictness)))
        return float(spacing) + (1.0 - q) * self.formation_relaxed_target_extra_m_v6_10

    def _v6_9_pair_relative_speed_delta(
        self,
        spacing_error_m: float,
        strictness: float,
    ) -> float:
        """Return follower-minus-predecessor speed preference in percentage points.

        Speed coordination remains active in all geometry. Relaxation changes the
        normal correction gain/deadband, but a severe positive gap always invokes
        full catch-up so a multi-metre separation cannot persist merely because
        the pair is turning or laterally offset.
        """
        strictness = min(1.0, max(0.0, strictness))
        deadband = (
            self.formation_strict_deadband_m_v6_9 * strictness
            + self.formation_relaxed_deadband_m_v6_9 * (1.0 - strictness)
        )
        hard_error = (
            self.sequential_spacing_hard_error_m * strictness
            + self.formation_relaxed_hard_error_m_v6_9 * (1.0 - strictness)
        )
        magnitude = abs(float(spacing_error_m))
        if magnitude <= deadband:
            return 0.0
        severe_positive_gap = spacing_error_m >= self.formation_severe_gap_error_m_v6_10
        if severe_positive_gap:
            ratio = min(1.0, max(0.0, spacing_error_m / max(
                self.formation_severe_gap_error_m_v6_10, 1e-3
            )))
            gain = self.formation_severe_gain_v6_10
        else:
            span = max(0.05, hard_error - deadband)
            ratio = min(1.0, max(0.0, (magnitude - deadband) / span))
            gain = (
                self.formation_relaxed_gain_v6_9
                + (1.0 - self.formation_relaxed_gain_v6_9) * strictness
            )
        delta = ratio * self.formation_max_relative_speed_delta_percent_v6_9 * gain
        delta = min(self.formation_max_relative_speed_delta_percent_v6_9, delta)
        return math.copysign(delta, spacing_error_m)

    def _update_sequential_spacing_governor(self) -> None:
        if self.trail_convoy_enabled_v6_11:
            self._update_trail_velocity_governor_v6_11()
            return
        if not self.sequential_spacing_governor_enabled:
            return
        with self.lock:
            if self.coupled_mode_active:
                return
            order = list(self.ordered_robots)
            spacing = float(self.spacing_m)
            released = set(self.released_followers)

        poses: Dict[str, Pose] = {}
        for robot_id in order:
            pose = self._robot_pose(robot_id)
            if pose is None:
                return
            poses[robot_id] = pose

        # Unreleased robots never influence predecessors. Build the contiguous
        # released prefix so the sequential departure gate cannot deadlock.
        active_order: List[str] = []
        if order:
            active_order.append(order[0])
            for follower_id in order[1:]:
                if follower_id not in released:
                    break
                active_order.append(follower_id)

        desired = {robot_id: 100.0 for robot_id in order}
        if len(active_order) <= 1:
            self._publish_sequential_speed_limits(desired)
            return

        if not self.formation_velocity_governor_v6_9_enabled:
            # Retain the V6.8 pairwise controller as a guarded fallback.
            for index in range(1, len(active_order)):
                predecessor = active_order[index - 1]
                follower = active_order[index]
                gap = self._distance(poses[predecessor], poses[follower])
                error = gap - spacing
                if error > self.sequential_spacing_deadband_m:
                    desired[predecessor] = min(
                        desired[predecessor],
                        self._sequential_speed_percent_for_gap_error(error),
                    )
                elif error < -self.sequential_spacing_deadband_m:
                    desired[follower] = min(
                        desired[follower],
                        self._sequential_speed_percent_for_gap_error(-error),
                    )
            self._publish_sequential_speed_limits(desired)
            return

        # Solve all released robots as one velocity chain. Each pair contributes
        # a relative-speed preference (follower minus predecessor). Cumulative
        # scores naturally propagate a downstream lag upstream, so Robot 3 falling
        # behind can pace both Robot 2 and Robot 1 without contradictory pair caps.
        scores: Dict[str, float] = {active_order[0]: 0.0}
        pair_details = []
        strictness_values = []
        severe_catchup_active = False
        for index in range(1, len(active_order)):
            predecessor = active_order[index - 1]
            follower = active_order[index]
            (
                longitudinal_gap,
                euclidean_gap,
                lateral_error,
                heading_error,
                strictness,
            ) = self._v6_9_pair_geometry(poses[predecessor], poses[follower])
            effective_gap = self._v6_10_effective_pair_gap(
                longitudinal_gap, euclidean_gap, strictness
            )
            target_spacing = self._v6_10_pair_target_spacing(spacing, strictness)
            spacing_error = effective_gap - target_spacing
            if spacing_error >= self.formation_severe_gap_error_m_v6_10:
                severe_catchup_active = True
            relative_delta = self._v6_9_pair_relative_speed_delta(
                spacing_error,
                strictness,
            )
            scores[follower] = scores[predecessor] + relative_delta
            strictness_values.append(strictness)
            pair_details.append(
                (
                    predecessor,
                    follower,
                    longitudinal_gap,
                    euclidean_gap,
                    effective_gap,
                    target_spacing,
                    lateral_error,
                    heading_error,
                    strictness,
                    relative_delta,
                )
            )

        max_score = max(scores.values())
        min_score = min(scores.values())
        score_range = max_score - min_score
        speed_floor = (
            self.formation_severe_catchup_floor_percent_v6_10
            if severe_catchup_active
            else self.sequential_min_speed_percent
        )
        allowed_speed_span = max(0.0, 100.0 - speed_floor)
        scale = 1.0
        if score_range > allowed_speed_span and score_range > 1e-6:
            scale = allowed_speed_span / score_range

        for robot_id in active_order:
            percent = 100.0 - (max_score - scores[robot_id]) * scale
            desired[robot_id] = min(100.0, max(speed_floor, percent))

        # Tight/turning geometry changes strictness only. Coordination itself stays
        # active; once robots align again strictness automatically returns to 1.0.
        min_strictness = min(strictness_values) if strictness_values else 1.0
        if min_strictness >= 0.75:
            mode = 'STRICT'
        elif min_strictness >= 0.35:
            mode = 'MIXED'
        else:
            mode = 'RELAXED'

        now = time.monotonic()
        with self.lock:
            should_geometry_log = (
                mode != self.formation_v6_9_last_mode
                or now - self.formation_v6_9_last_geometry_log_wall
                >= self.formation_geometry_log_interval_sec_v6_9
            )
            if should_geometry_log:
                self.formation_v6_9_last_mode = mode
                self.formation_v6_9_last_geometry_log_wall = now
        if should_geometry_log:
            detail = ' | '.join(
                f'{pre}->{fol}:long={long_gap:.2f}m,euc={euc:.2f}m,'
                f'eff={eff:.2f}m,target={target:.2f}m,lat={lat:.2f}m,'
                f'head={head:.2f}rad,q={q:.2f},dv={dv:+.0f}%'
                for (
                    pre, fol, long_gap, euc, eff, target, lat, head, q, dv
                ) in pair_details
            )
            targets = ','.join(
                f'{robot_id}={desired[robot_id]:.0f}%'
                for robot_id in active_order
            )
            self.get_logger().info(
                'F2 V6.10 FORMATION VELOCITY COORDINATION | '
                f'mode={mode} | spacing={spacing:.2f}m | '
                f'severe_catchup={severe_catchup_active} | {detail} | targets={targets}'
            )

        self._publish_sequential_speed_limits(desired)

    def _reset_coupled_speed_limits(self) -> None:
        if not (
            self.coupled_spacing_governor_enabled
            or self.sequential_spacing_governor_enabled
        ):
            return
        # nav2_msgs/SpeedLimit defines speed_limit=0.0 as "no limit". Use that
        # terminal value so Fleet does not leave any speed policy behind.
        for robot_id, publisher in self.coupled_speed_limit_publishers.items():
            message = SpeedLimit()
            message.header.stamp = self.get_clock().now().to_msg()
            message.percentage = True
            message.speed_limit = 0.0
            publisher.publish(message)
            with self.lock:
                self.coupled_last_speed_percent[robot_id] = 100.0
                self.sequential_last_speed_update_wall[robot_id] = time.monotonic()

    def _predecessor_heading(
        self, follower_id: str, predecessor: Pose
    ) -> float:
        px = float(predecessor.position.x)
        py = float(predecessor.position.y)
        previous = self.previous_predecessor_xy.get(follower_id)
        heading = self._yaw_from_quaternion(predecessor.orientation)
        if previous is not None:
            dx = px - previous[0]
            dy = py - previous[1]
            if math.hypot(dx, dy) >= self.motion_heading_distance_m:
                heading = math.atan2(dy, dx)
        self.previous_predecessor_xy[follower_id] = (px, py)
        return heading

    def _wait_for_ownership_confirmation(self, timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline and not self.cancel_event.is_set():
            with self.lock:
                if self.ownership_confirmed:
                    return True
            time.sleep(0.05)
        return False

    def _robot_pose(self, robot_id: str) -> Optional[Pose]:
        with self.lock:
            view = self.robots.get(robot_id)
            if view is None or not view.pose_ready or not view.localization_ready:
                return None
            return self._copy_pose(view.pose)

    def _slot_from_pose(
        self,
        predecessor: Pose,
        heading: float,
        spacing: float,
    ) -> Pose:
        target = Pose()
        target.position.x = float(predecessor.position.x) - spacing * math.cos(heading)
        target.position.y = float(predecessor.position.y) - spacing * math.sin(heading)
        target.position.z = 0.0
        target.orientation = self._quaternion_from_yaw(heading)
        return target

    def _stamped(self, pose: Pose) -> PoseStamped:
        result = PoseStamped()
        result.header.frame_id = self.global_frame
        result.header.stamp = self.get_clock().now().to_msg()
        result.pose = self._copy_pose(pose)
        return result

    def _send_goal(
        self,
        robot_id: str,
        target: PoseStamped,
        label: str,
    ) -> GoalTicket:
        with self.lock:
            self.goal_generation[robot_id] += 1
            generation = self.goal_generation[robot_id]

        dispatch_target = self._copy_pose_stamped(target)
        dispatch_target.header.stamp = self.get_clock().now().to_msg()
        ticket = GoalTicket(
            robot_id=robot_id,
            generation=generation,
            target=self._copy_pose_stamped(dispatch_target),
            label=label,
        )
        with self.lock:
            self.current_tickets[robot_id] = ticket
            self.route_style_paused_tickets.pop(robot_id, None)
            self.route_style_pause_failures.pop(robot_id, None)
        goal = NavigateToPose.Goal()
        goal.pose = self._copy_pose_stamped(dispatch_target)
        goal.behavior_tree = f'{ROBOT_ROUTE_PREFIX}{robot_id}'

        accepted_event = ticket.accepted_event
        result_event = ticket.result_event
        future = self.router_client.send_goal_async(goal)
        future.add_done_callback(
            lambda done, current=ticket, gen=generation,
            accepted=accepted_event, result=result_event:
            self._goal_response_cb(
                current,
                gen,
                accepted,
                result,
                done,
            )
        )
        return ticket

    def _goal_response_cb(
        self,
        ticket: GoalTicket,
        generation: int,
        accepted_event: threading.Event,
        result_event: threading.Event,
        future,
    ) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001
            with self.lock:
                stale = (
                    generation != self.goal_generation[ticket.robot_id]
                    or self.current_tickets.get(ticket.robot_id) is not ticket
                )
                if not stale:
                    if ticket.fleet_pause_requested:
                        ticket.fleet_pause_terminal = True
                        ticket.error = ''
                    else:
                        ticket.error = f'{ticket.robot_id} send failed: {exc}'
                    if not ticket.fleet_pause_requested:
                        self.current_tickets.pop(ticket.robot_id, None)
            accepted_event.set()
            result_event.set()
            if stale:
                self.get_logger().warning(
                    'F2 STALE FRONT GOAL RESPONSE IGNORED | '
                    f'robot={ticket.robot_id} | callback_generation={generation} | '
                    f'current_generation={self.goal_generation[ticket.robot_id]}'
                )
            return

        with self.lock:
            stale = (
                generation != self.goal_generation[ticket.robot_id]
                or self.current_tickets.get(ticket.robot_id) is not ticket
            )

        if stale:
            if goal_handle is not None and goal_handle.accepted:
                try:
                    goal_handle.cancel_goal_async()
                except Exception as exc:  # noqa: BLE001
                    self.get_logger().error(
                        'F2 STALE FRONT GOAL CANCEL FAILED | '
                        f'robot={ticket.robot_id} | '
                        f'callback_generation={generation} | error={exc}'
                    )
            accepted_event.set()
            result_event.set()
            self.get_logger().warning(
                'F2 STALE FRONT GOAL RESPONSE IGNORED | '
                f'robot={ticket.robot_id} | callback_generation={generation} | '
                f'current_generation={self.goal_generation[ticket.robot_id]}'
            )
            return

        if goal_handle is None or not goal_handle.accepted:
            with self.lock:
                # Generation may change between the first stale check and this
                # lock acquisition. Recheck before mutating the current ticket.
                stale = (
                    generation != self.goal_generation[ticket.robot_id]
                    or self.current_tickets.get(ticket.robot_id) is not ticket
                )
                if not stale:
                    if ticket.fleet_pause_requested:
                        ticket.fleet_pause_terminal = True
                        ticket.error = ''
                    else:
                        ticket.error = (
                            f'{ticket.robot_id} router rejected {ticket.label}'
                        )
                    if not ticket.fleet_pause_requested:
                        self.current_tickets.pop(ticket.robot_id, None)
            accepted_event.set()
            result_event.set()
            return

        with self.lock:
            stale = (
                generation != self.goal_generation[ticket.robot_id]
                or self.current_tickets.get(ticket.robot_id) is not ticket
            )
            if not stale:
                ticket.goal_handle = goal_handle
                ticket.accepted = True
                self.active_goal_robots.add(ticket.robot_id)

        if stale:
            try:
                goal_handle.cancel_goal_async()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(
                    'F2 STALE ACCEPTED FRONT GOAL CANCEL FAILED | '
                    f'robot={ticket.robot_id} | '
                    f'callback_generation={generation} | error={exc}'
                )
            accepted_event.set()
            result_event.set()
            return

        accepted_event.set()
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda done, current=ticket, gen=generation,
            result=result_event:
            self._goal_result_cb(current, gen, result, done)
        )

    def _goal_result_cb(
        self,
        ticket: GoalTicket,
        generation: int,
        result_event: threading.Event,
        future,
    ) -> None:
        try:
            wrapped = future.result()
            status = int(wrapped.status)
            result_error = ''
        except Exception as exc:  # noqa: BLE001
            status = GoalStatus.STATUS_ABORTED
            result_error = f'{ticket.robot_id} result failed: {exc}'

        with self.lock:
            stale = (
                generation != self.goal_generation[ticket.robot_id]
                or self.current_tickets.get(ticket.robot_id) is not ticket
            )
            if stale:
                current_generation = self.goal_generation[ticket.robot_id]
            else:
                current_generation = generation
                ticket.status = status
                if ticket.fleet_pause_requested:
                    ticket.fleet_pause_terminal = True
                    ticket.error = ''
                elif result_error:
                    ticket.error = result_error
                elif ticket.status != GoalStatus.STATUS_SUCCEEDED:
                    ticket.error = (
                        f'{ticket.robot_id} {ticket.label} ended with '
                        f'status={ticket.status}'
                    )
                self.active_goal_robots.discard(ticket.robot_id)
                if not ticket.fleet_pause_requested:
                    self.current_tickets.pop(ticket.robot_id, None)

        result_event.set()
        if stale:
            self.get_logger().warning(
                'F2 STALE FRONT RESULT IGNORED | '
                f'robot={ticket.robot_id} | callback_generation={generation} | '
                f'current_generation={current_generation}'
            )

    def _pause_front_ticket_for_fleet(self, ticket: GoalTicket) -> bool:
        """Cancel the complete front action and preserve its fleet stage target.

        This intentionally mirrors multi_robot_route_manager. It does not use
        /omokai/navigation/pause_request for an operator-style preserved front
        action. The current front action becomes terminal, and fleet resume
        creates a brand-new front action for the exact preserved target.
        """
        robot_id = ticket.robot_id
        now = time.monotonic()
        with self.lock:
            if not self.active:
                return True
            if ticket.result_event.is_set() and not ticket.fleet_pause_requested:
                if self.current_tickets.get(robot_id) is ticket:
                    self.current_tickets.pop(robot_id, None)
                return True
            first_request = not ticket.fleet_pause_requested
            if first_request:
                ticket.fleet_pause_requested = True
                ticket.fleet_pause_terminal = ticket.result_event.is_set()
                ticket.fleet_pause_started_wall = now
                ticket.internal_cancel_requested = True
                ticket.internal_cancel_reason = 'USER_FLEET_ROUTE_STYLE_PAUSE'
                self.route_style_paused_tickets[robot_id] = ticket
                self.route_style_pause_failures.pop(robot_id, None)

        if first_request:
            self.get_logger().warning(
                'F2 EXACT MULTIROBOT-STYLE FRONT PAUSE REQUESTED | '
                f'robot={robot_id} | stage={ticket.label} | '
                'preserving target and canceling the complete front router action'
            )

        if ticket.result_event.is_set():
            newly_terminal = not ticket.fleet_pause_terminal
            ticket.fleet_pause_terminal = True
            with self.lock:
                self.route_style_pause_failures.pop(robot_id, None)
            if newly_terminal:
                self.get_logger().warning(
                    'F2 EXACT MULTIROBOT-STYLE FRONT PAUSE COMPLETE | '
                    f'robot={robot_id} | stage={ticket.label} | '
                    'front action is terminal; target remains fleet-owned'
                )
            return True

        goal_handle = ticket.goal_handle
        if goal_handle is not None and ticket.cancel_future is None:
            try:
                ticket.cancel_future = goal_handle.cancel_goal_async()
                self.get_logger().warning(
                    'F2 EXACT MULTIROBOT-STYLE FRONT CANCEL DISPATCHED | '
                    f'robot={robot_id} | stage={ticket.label}'
                )
            except Exception as exc:  # noqa: BLE001
                reason = f'direct front-action cancel request failed: {exc}'
                with self.lock:
                    self.route_style_pause_failures[robot_id] = reason
                self.get_logger().error(
                    'F2 EXACT MULTIROBOT-STYLE FRONT CANCEL FAILED | '
                    f'robot={robot_id} | stage={ticket.label} | {reason}'
                )
                return False

        pause_started = ticket.fleet_pause_started_wall or now
        cancel_timeout = (
            self.internal_cancel_ack_timeout_sec
            + self.leader_cancel_result_grace_sec
        )
        if (now - pause_started) >= cancel_timeout:
            reason = (
                f'{robot_id} front action did not reach terminal cancellation '
                f'within {cancel_timeout:.1f}s'
            )
            with self.lock:
                previous = self.route_style_pause_failures.get(robot_id)
                self.route_style_pause_failures[robot_id] = reason
            if previous != reason:
                self.get_logger().error(
                    'F2 EXACT MULTIROBOT-STYLE FRONT PAUSE PENDING | '
                    f'robot={robot_id} | {reason}'
                )
        return False

    def _restart_front_ticket_after_fleet_pause(
        self,
        ticket: GoalTicket,
    ) -> bool:
        """Dispatch the preserved target as a brand-new front action."""
        robot_id = ticket.robot_id
        if not ticket.fleet_pause_requested or not ticket.result_event.is_set():
            return False
        if ticket.execution_mode == 'FOLLOW_PATH_V6_12':
            if not self.shared_follow_path_router_client_v6_12.server_is_ready():
                return False
        elif not self.router_client.server_is_ready():
            return False

        dispatch_target = self._copy_pose_stamped(ticket.target)
        dispatch_target.header.stamp = self.get_clock().now().to_msg()

        with self.lock:
            self.goal_generation[robot_id] += 1
            generation = self.goal_generation[robot_id]
            ticket.generation = generation
            ticket.target = self._copy_pose_stamped(dispatch_target)
            ticket.accepted_event = threading.Event()
            ticket.result_event = threading.Event()
            ticket.accepted = False
            ticket.status = GoalStatus.STATUS_UNKNOWN
            ticket.error = ''
            ticket.local_timeout_reason = ''
            ticket.goal_handle = None
            ticket.cancel_future = None
            ticket.internal_cancel_requested = False
            ticket.internal_cancel_reason = ''
            ticket.fleet_pause_requested = False
            ticket.fleet_pause_terminal = False
            ticket.fleet_pause_started_wall = None
            ticket.fleet_resume_count += 1
            self.current_tickets[robot_id] = ticket
            self.route_style_paused_tickets.pop(robot_id, None)
            self.route_style_pause_failures.pop(robot_id, None)
            self.paused_by_f2.discard(robot_id)

        accepted_event = ticket.accepted_event
        result_event = ticket.result_event
        if ticket.execution_mode == 'FOLLOW_PATH_V6_12':
            remaining_path = self._v6_12_remaining_path_for_robot(robot_id)
            if remaining_path is None or len(remaining_path.poses) < 2:
                ticket.error = f'{robot_id} has no remaining V6.12 master path on resume'
                ticket.result_event.set()
                return False
            ticket.follow_path = copy.deepcopy(remaining_path)
            if remaining_path.poses:
                ticket.target = self._copy_pose_stamped(remaining_path.poses[-1])
            goal = FollowPath.Goal()
            goal.path = copy.deepcopy(remaining_path)
            goal.controller_id = f'__omokai_fleet_path__:{robot_id}|'
            goal.goal_checker_id = ''
            goal.progress_checker_id = ''
            future = self.shared_follow_path_router_client_v6_12.send_goal_async(goal)
        else:
            goal = NavigateToPose.Goal()
            goal.pose = self._copy_pose_stamped(dispatch_target)
            goal.behavior_tree = f'{ROBOT_ROUTE_PREFIX}{robot_id}'
            future = self.router_client.send_goal_async(goal)
        future.add_done_callback(
            lambda done, current=ticket, gen=generation,
            accepted=accepted_event, result=result_event:
            self._goal_response_cb(
                current,
                gen,
                accepted,
                result,
                done,
            )
        )
        self.get_logger().warning(
            'F2 EXACT MULTIROBOT-STYLE FRESH FRONT GOAL SENT | '
            f'robot={robot_id} | stage={ticket.label} | '
            f'generation={generation} | '
            f'resume_count={ticket.fleet_resume_count} | '
            'new router action created from preserved target; PAUSED latch replaced by SENDING'
        )
        return True

    def _wait_for_route_style_ticket_resume(
        self,
        ticket: GoalTicket,
    ) -> Tuple[bool, float, str]:
        """Wait until a fleet-paused ticket is reissued and accepted."""
        pause_started = ticket.fleet_pause_started_wall or time.monotonic()
        while ticket.fleet_pause_requested:
            if self.cancel_event.is_set():
                return False, 0.0, 'fleet cancel received while paused'
            self._synchronize_holds()
            time.sleep(0.05)

        if not self._wait_for_acceptance(ticket):
            return False, 0.0, ticket.error or 'fresh resume goal was rejected'

        held_duration = max(0.0, time.monotonic() - pause_started)
        return True, held_duration, ''

    def _wait_for_acceptance(self, ticket: GoalTicket) -> bool:
        deadline = time.monotonic() + self.goal_accept_timeout_sec
        while time.monotonic() < deadline and not ticket.accepted_event.is_set():
            if self.cancel_event.is_set():
                return False
            self._synchronize_holds()
            time.sleep(0.05)
        if not ticket.accepted_event.is_set():
            ticket.error = f'{ticket.robot_id} goal acceptance timed out'
            return False
        return bool(ticket.accepted)

    def _wait_for_ticket(
        self,
        ticket: GoalTicket,
        timeout_sec: float,
        monitor_progress: bool = False,
    ) -> Tuple[bool, str]:
        if not self._wait_for_acceptance(ticket):
            return False, ticket.error or 'goal was not accepted'

        started_wall = time.monotonic()
        deadline = started_wall + timeout_sec
        best_distance: Optional[float] = None
        last_progress_wall = started_wall

        hold_started_wall: Optional[float] = None
        bounded_hold_started_wall: Optional[float] = None
        hold_reason = ''
        hold_clear_since: Optional[float] = None

        while True:
            if ticket.result_event.is_set():
                if ticket.fleet_pause_requested:
                    resumed, held_duration, resume_reason = (
                        self._wait_for_route_style_ticket_resume(ticket)
                    )
                    if not resumed:
                        return False, resume_reason or (
                            f'{ticket.robot_id} fleet resume was canceled'
                        )
                    deadline += held_duration
                    started_wall += held_duration
                    last_progress_wall = time.monotonic()
                    best_distance = None
                    hold_started_wall = None
                    bounded_hold_started_wall = None
                    hold_reason = ''
                    hold_clear_since = None
                    self.get_logger().warning(
                        'F2 FOLLOWER ROUTE-STYLE RESUMED | '
                        f'robot={ticket.robot_id} | stage={ticket.label} | '
                        f'held={held_duration:.1f}s | '
                        'fresh front action accepted; watchdog reset'
                    )
                    continue
                with self.lock:
                    finalization_context = bool(
                        self.finalization_hold_active
                        or self.phase.startswith('FINALIZING')
                    )
                if (
                    finalization_context
                    and not self._wait_for_finalization_resume_barrier(
                        ticket.robot_id,
                        f'{ticket.label}_terminal_result',
                    )
                ):
                    return False, (
                        f'{ticket.robot_id} {ticket.label} canceled while waiting '
                        'for the finalization resume barrier'
                    )
                break

            if self.cancel_event.is_set():
                return False, f'{ticket.robot_id} goal canceled by fleet request'

            now = time.monotonic()
            hold_active, current_hold_reason, hold_bounded = (
                self._continuation_hold_state(ticket.robot_id)
            )
            if self.physical_recovery_continuation_enabled and hold_active:
                hold_clear_since = None
                if hold_started_wall is None:
                    hold_started_wall = now
                    hold_reason = current_hold_reason
                    self.get_logger().warning(
                        'F2 FOLLOWER CONTINUATION HOLD | '
                        f'robot={ticket.robot_id} | stage={ticket.label} | '
                        f'reason={current_hold_reason} | watchdog frozen.'
                    )
                if hold_bounded:
                    if bounded_hold_started_wall is None:
                        bounded_hold_started_wall = now
                    elif (
                        now - bounded_hold_started_wall
                        >= self.physical_recovery_continuation_timeout_sec
                    ):
                        ticket.local_timeout_reason = (
                            'physical/safety recovery hold exceeded '
                            f'{self.physical_recovery_continuation_timeout_sec:.1f}s '
                            f'(last_reason={current_hold_reason})'
                        )
                        ticket.error = (
                            f'{ticket.robot_id} {ticket.label} '
                            f'{ticket.local_timeout_reason}'
                        )
                        break
                else:
                    bounded_hold_started_wall = None
                self._synchronize_holds()
                time.sleep(0.10)
                continue

            if hold_started_wall is not None:
                if hold_clear_since is None:
                    hold_clear_since = now
                if (
                    now - hold_clear_since
                    < self.physical_recovery_resume_confirmation_sec
                ):
                    self._synchronize_holds()
                    time.sleep(0.10)
                    continue
                held_duration = now - hold_started_wall
                deadline += held_duration
                started_wall += held_duration
                last_progress_wall = now
                self.get_logger().warning(
                    'F2 FOLLOWER CONTINUATION RESUMED | '
                    f'robot={ticket.robot_id} | stage={ticket.label} | '
                    f'held={held_duration:.1f}s | previous_reason={hold_reason}.'
                )
                hold_started_wall = None
                bounded_hold_started_wall = None
                hold_reason = ''
                hold_clear_since = None

            if now >= deadline:
                break

            if monitor_progress:
                actual = self._robot_pose(ticket.robot_id)
                if actual is not None:
                    current_distance = self._distance(actual, ticket.target.pose)
                    if best_distance is None:
                        best_distance = current_distance
                        last_progress_wall = now
                    elif (
                        current_distance
                        <= best_distance - self.follower_progress_improvement_m
                    ):
                        best_distance = current_distance
                        last_progress_wall = now

                    if (
                        now - started_wall >= 5.0
                        and now - last_progress_wall
                        >= self.follower_no_progress_timeout_sec
                    ):
                        ticket.local_timeout_reason = (
                            f'no material pose progress for '
                            f'{self.follower_no_progress_timeout_sec:.1f}s '
                            f'(distance={current_distance:.3f}m)'
                        )
                        ticket.error = (
                            f'{ticket.robot_id} {ticket.label} '
                            f'{ticket.local_timeout_reason}'
                        )
                        break

            with self.lock:
                finalization_tick = (
                    self.finalization_hold_active
                    and self.finalization_active_robot == ticket.robot_id
                )
            if finalization_tick:
                self._finalization_handoff_tick(ticket.robot_id)
            self._synchronize_holds()
            time.sleep(0.10)

        if not ticket.result_event.is_set() and not ticket.local_timeout_reason:
            ticket.local_timeout_reason = (
                f'local stage timeout after {timeout_sec:.1f}s'
            )
            ticket.error = (
                f'{ticket.robot_id} {ticket.label} '
                f'{ticket.local_timeout_reason}'
            )

        if ticket.local_timeout_reason and not ticket.result_event.is_set():
            self._cancel_ticket_direct(
                ticket,
                ticket.local_timeout_reason,
                self.follower_cancel_result_grace_sec,
            )

        if not ticket.result_event.is_set():
            # The router may still be completing its cancel handshake. STATUS_UNKNOWN
            # is retained, but local_timeout_reason makes this a bounded retryable
            # coordinator timeout rather than an unexplained Nav2 terminal result.
            return False, ticket.error or (
                f'{ticket.robot_id} {ticket.label} did not return a result'
            )
        if ticket.status != GoalStatus.STATUS_SUCCEEDED:
            return False, ticket.error or f'goal status={ticket.status}'
        return True, 'succeeded'

    def _cancel_ticket_direct(
        self,
        ticket: GoalTicket,
        reason: str,
        result_grace_sec: float,
        synchronize_holds: bool = True,
    ) -> bool:
        """Cancel only this action ticket without invoking the RViz hard-stop topic.

        The public cancel_request topic is intentionally reserved for explicit
        user/fleet hard stops. Internal F2 transitions use the action goal handle
        so the router can finish its normal cancellation handshake without
        classifying the event as an RViz selector cancel button.
        """
        ticket.internal_cancel_requested = True
        ticket.internal_cancel_reason = str(reason)
        if ticket.result_event.is_set():
            return True

        acceptance_deadline = time.monotonic() + self.internal_cancel_ack_timeout_sec
        while ticket.goal_handle is None and time.monotonic() < acceptance_deadline:
            if ticket.result_event.is_set():
                return True
            if synchronize_holds:
                self._synchronize_holds()
            time.sleep(0.02)

        goal_handle = ticket.goal_handle
        if goal_handle is None:
            ticket.error = (
                ticket.error
                or f'{ticket.robot_id} {ticket.label} has no accepted goal handle '
                'for internal cancellation'
            )
            return False

        try:
            cancel_future = goal_handle.cancel_goal_async()
            ticket.cancel_future = cancel_future
        except Exception as exc:  # noqa: BLE001
            ticket.error = (
                f'{ticket.robot_id} {ticket.label} direct cancel request failed: {exc}'
            )
            return False

        cancel_ack_deadline = time.monotonic() + self.internal_cancel_ack_timeout_sec
        while time.monotonic() < cancel_ack_deadline and not cancel_future.done():
            if ticket.result_event.is_set():
                return True
            if synchronize_holds:
                self._synchronize_holds()
            time.sleep(0.02)

        if cancel_future.done():
            try:
                cancel_future.result()
            except Exception as exc:  # noqa: BLE001
                ticket.error = (
                    f'{ticket.robot_id} {ticket.label} direct cancel acknowledgement '
                    f'failed: {exc}'
                )

        result_deadline = time.monotonic() + max(0.25, result_grace_sec)
        while time.monotonic() < result_deadline and not ticket.result_event.is_set():
            if synchronize_holds:
                self._synchronize_holds()
            time.sleep(0.02)
        return ticket.result_event.is_set()

    def _leader_retry_allowed(
        self,
        leader: str,
        ticket: GoalTicket,
    ) -> Tuple[bool, str]:
        retryable_terminal = ticket.status == GoalStatus.STATUS_ABORTED
        retryable_local_timeout = bool(ticket.local_timeout_reason) and (
            ticket.status in {
                GoalStatus.STATUS_UNKNOWN,
                GoalStatus.STATUS_CANCELED,
                GoalStatus.STATUS_ABORTED,
            }
            or not ticket.result_event.is_set()
        )
        if not (retryable_terminal or retryable_local_timeout):
            return False, ticket.error or (
                f'{leader} leader goal ended with non-retryable '
                f'status={ticket.status}'
            )

        with self.lock:
            retry_attempt = self.leader_retry_attempt
            view = self.robots.get(leader)
            all_ready = self.all_agents_ready
            ownership_ok = (
                self.ownership_confirmed
                and self.fleet_mode == 'FORMATION'
                and self.fleet_formation == 'COLUMN'
                and self.fleet_mission_id == self.mission_id
            )
            if view is None:
                return False, f'No fleet state exists for leader {leader}'
            pose_ready = view.pose_ready
            localization_ready = view.localization_ready
            nav_token = self._navigation_state_token(view.navigation_state)

        if retry_attempt >= self.leader_abort_retry_count:
            return False, (
                f'{leader} exhausted {self.leader_abort_retry_count} '
                'guarded leader retry attempt(s)'
            )
        if not ownership_ok:
            return False, 'Fleet COLUMN ownership was lost before leader retry'
        if not all_ready or not pose_ready or not localization_ready:
            return False, (
                f'{leader} abort is not retryable because fleet/localization '
                'readiness is unhealthy'
            )
        if nav_token in self.unsafe_navigation_states:
            return False, (
                f'{leader} abort is not retryable while navigation state is '
                f'{nav_token}'
            )
        return True, ''

    def _wait_for_leader_retry_ready(self, leader: str) -> bool:
        deadline = time.monotonic() + self.leader_retry_ready_timeout_sec
        terminal_or_idle = {
            'ABORTED', 'CANCELED', 'IDLE', 'UNKNOWN', 'SUCCEEDED'
        }
        while time.monotonic() < deadline:
            if self.cancel_event.is_set():
                return False
            with self.lock:
                view = self.robots.get(leader)
                all_ready = self.all_agents_ready
                ownership_ok = (
                    self.ownership_confirmed
                    and self.fleet_mode == 'FORMATION'
                    and self.fleet_formation == 'COLUMN'
                    and self.fleet_mission_id == self.mission_id
                )
                if view is None:
                    return False
                ready = (
                    all_ready
                    and ownership_ok
                    and view.pose_ready
                    and view.localization_ready
                )
                token = self._navigation_state_token(view.navigation_state)
            if not ready or token in self.unsafe_navigation_states:
                return False
            if token in terminal_or_idle:
                return True
            self._synchronize_holds()
            time.sleep(0.10)
        return False

    def _wait_retry_backoff(self) -> bool:
        deadline = time.monotonic() + self.leader_abort_retry_backoff_sec
        while time.monotonic() < deadline:
            if self.cancel_event.is_set():
                return False
            self._synchronize_holds()
            time.sleep(0.10)
        return True

    def _clear_leader_retry_hold(self) -> None:
        with self.lock:
            self.retry_hold_active = False
            self.retry_hold_reason = ''
            self.retry_hold_robot = ''
            self.hold_clear_since_wall = None
        self._synchronize_holds()

    def _pose_errors(self, actual: Pose, target: Pose) -> Tuple[float, float]:
        position_error = self._distance(actual, target)
        actual_yaw = self._yaw_from_quaternion(actual.orientation)
        target_yaw = self._yaw_from_quaternion(target.orientation)
        yaw_error = abs(self._angle_difference(actual_yaw, target_yaw))
        return position_error, yaw_error

    def _pose_target_accepted(self, robot_id: str, target: Pose) -> bool:
        actual = self._robot_pose(robot_id)
        if actual is None:
            return False
        position_error, yaw_error = self._pose_errors(actual, target)
        return (
            position_error <= self.follower_pose_accept_position_m
            and yaw_error <= self.follower_pose_accept_yaw_rad
        )

    def _pace_upstream_for_pre_spin_v6_10(self, robot_id: str) -> None:
        """Temporarily pace robots ahead while a released follower rotates in place."""
        with self.lock:
            order = list(self.ordered_robots)
        if robot_id not in order:
            return
        index = order.index(robot_id)
        if index <= 0:
            return
        desired = {rid: 100.0 for rid in order}
        for upstream_id in order[:index]:
            desired[upstream_id] = self.pre_spin_upstream_pace_percent_v6_10
        self.get_logger().warning(
            'F2 V6.10 PRE-SPIN UPSTREAM PACE | '
            f'robot={robot_id} | upstream={order[:index]} | '
            f'limit={self.pre_spin_upstream_pace_percent_v6_10:.0f}% | '
            'predecessors are temporarily paced so the aligning follower does not lose clearance'
        )
        self._publish_sequential_speed_limits(desired, force=True)

    def _pre_spin_decision_v6_10(
        self,
        robot_id: str,
        target: PoseStamped,
    ) -> Tuple[bool, str, float, float, float]:
        current = self._robot_pose(robot_id)
        if current is None:
            return False, 'NO_LIVE_POSE', 0.0, 0.0, 0.0
        dx = float(target.pose.position.x) - float(current.position.x)
        dy = float(target.pose.position.y) - float(current.position.y)
        distance = math.hypot(dx, dy)
        if distance <= self.pre_spin_min_translation_m_v6_10:
            desired_heading = self._yaw_from_quaternion(target.pose.orientation)
        else:
            desired_heading = math.atan2(dy, dx)
        current_heading = self._yaw_from_quaternion(current.orientation)
        turn = abs(self._angle_difference(desired_heading, current_heading))
        if not self.pre_spin_enabled_v6_10:
            return False, 'DISABLED', desired_heading, distance, turn
        if turn >= self.pre_spin_behind_turn_rad_v6_10:
            return True, 'TARGET_BEHIND', desired_heading, distance, turn
        if (
            distance <= self.pre_spin_close_distance_m_v6_10
            and turn >= self.pre_spin_close_turn_rad_v6_10
        ):
            return True, 'CLOSE_TARGET', desired_heading, distance, turn
        if turn >= self.pre_spin_sharp_turn_rad_v6_10:
            return True, 'SHARP_TURN', desired_heading, distance, turn
        return False, 'DIRECT_TRANSLATION_OK', desired_heading, distance, turn

    def _execute_pre_spin_v6_10(
        self,
        robot_id: str,
        target: PoseStamped,
        label: str,
        phase: str,
    ) -> Tuple[bool, str]:
        required, reason, heading, distance, turn = self._pre_spin_decision_v6_10(
            robot_id, target
        )
        if not required:
            return True, reason
        self.get_logger().warning(
            'F2 V6.10 PRE-SPIN START | '
            f'robot={robot_id} | label={label} | reason={reason} | '
            f'distance={distance:.3f}m | turn={turn:.3f}rad | '
            f'target_heading={heading:.3f}rad | same_position=TRUE'
        )
        aligned, align_reason = self._execute_heading_alignment(
            robot_id, heading, label, phase
        )
        if not aligned:
            return False, align_reason
        final_error = self._heading_error(robot_id, heading)
        self.get_logger().warning(
            'F2 V6.10 PRE-SPIN COMPLETE | '
            f'robot={robot_id} | label={label} | reason={reason} | '
            f'yaw_error={(final_error if final_error is not None else math.inf):.3f}rad'
        )
        return True, 'pre-spin complete'

    def _heading_alignment_target(
        self,
        robot_id: str,
        desired_heading: float,
    ) -> Tuple[Optional[PoseStamped], str]:
        current = self._robot_pose(robot_id)
        if current is None:
            return None, f'no live pose for {robot_id} during heading alignment'
        target = self._copy_pose(current)
        target.position.z = 0.0
        target.orientation = self._quaternion_from_yaw(desired_heading)
        return self._stamped(target), ''

    def _heading_error(self, robot_id: str, desired_heading: float) -> Optional[float]:
        current = self._robot_pose(robot_id)
        if current is None:
            return None
        current_yaw = self._yaw_from_quaternion(current.orientation)
        return abs(self._angle_difference(desired_heading, current_yaw))

    def _execute_heading_alignment(
        self,
        robot_id: str,
        desired_heading: float,
        label: str,
        phase: str,
    ) -> Tuple[bool, str]:
        error = self._heading_error(robot_id, desired_heading)
        if error is None:
            return False, f'{robot_id} has no live pose for {label}'
        if error <= self.pre_slot_heading_alignment_yaw_tolerance_rad:
            return True, 'heading already aligned'
        if not self.pre_slot_heading_alignment_enabled:
            return False, (
                f'{robot_id} requires {error:.2f}rad heading correction for {label}, '
                'but V6.7 heading alignment is disabled'
            )

        target, reason = self._heading_alignment_target(robot_id, desired_heading)
        if target is None:
            return False, reason
        self._set_phase(
            phase,
            (
                f'{robot_id} is aligning heading before {label}; '
                f'heading_error={error:.2f}rad'
            ),
        )
        self.get_logger().warning(
            'F2 V6.7 HEADING ALIGNMENT START | '
            f'robot={robot_id} | label={label} | heading_error={error:.3f}rad | '
            'translation target is the current live position'
        )
        if not self._wait_for_finalization_resume_barrier(
            robot_id,
            f'heading_alignment_{label}',
        ):
            return False, f'{robot_id} heading alignment canceled by resume barrier'
        self._record_target(robot_id, target)
        ticket = self._send_goal(robot_id, target, f'heading_align_{label}')
        ok, wait_reason = self._wait_for_ticket(
            ticket,
            self.pre_slot_heading_alignment_timeout_sec,
            monitor_progress=False,
        )
        final_error = self._heading_error(robot_id, desired_heading)
        if final_error is not None and (
            final_error <= self.pre_slot_heading_alignment_yaw_tolerance_rad
        ):
            self.get_logger().warning(
                'F2 V6.7 HEADING ALIGNMENT COMPLETE | '
                f'robot={robot_id} | label={label} | yaw_error={final_error:.3f}rad'
            )
            return True, 'heading aligned'
        if ok:
            return True, 'heading alignment action succeeded'
        return False, wait_reason or (
            f'{robot_id} heading alignment failed; yaw_error={final_error}'
        )

    def _ensure_pre_slot_approach_alignment(
        self,
        robot_id: str,
        pre_slot: PoseStamped,
        label: str,
    ) -> Tuple[bool, str]:
        current = self._robot_pose(robot_id)
        if current is None:
            return False, f'no live pose for {robot_id} before {label}'
        dx = float(pre_slot.pose.position.x) - float(current.position.x)
        dy = float(pre_slot.pose.position.y) - float(current.position.y)
        distance = math.hypot(dx, dy)
        if distance <= 1e-3:
            desired_heading = self._yaw_from_quaternion(pre_slot.pose.orientation)
        else:
            desired_heading = math.atan2(dy, dx)
        current_yaw = self._yaw_from_quaternion(current.orientation)
        approach_turn = abs(self._angle_difference(desired_heading, current_yaw))
        if approach_turn <= self.pre_slot_max_approach_angle_rad:
            return True, 'pre-slot approach is within preferred turn limit'
        self.get_logger().warning(
            'F2 V6.7 SHARP PRE-SLOT APPROACH BLOCKED | '
            f'robot={robot_id} | label={label} | required_turn={approach_turn:.3f}rad | '
            f'limit={self.pre_slot_max_approach_angle_rad:.3f}rad | '
            'performing heading alignment before translation'
        )
        aligned, reason = self._execute_heading_alignment(
            robot_id,
            desired_heading,
            label,
            f'FINALIZING_{robot_id.upper()}_HEADING_ALIGN',
        )
        if not aligned:
            return False, reason
        current_after = self._robot_pose(robot_id)
        if current_after is None:
            return False, f'no live pose for {robot_id} after heading alignment'
        remaining_turn = abs(
            self._angle_difference(
                desired_heading,
                self._yaw_from_quaternion(current_after.orientation),
            )
        )
        if remaining_turn > self.pre_slot_max_approach_angle_rad:
            return False, (
                f'{robot_id} remained {remaining_turn:.2f}rad away from the '
                f'pre-slot approach heading after alignment; limit='
                f'{self.pre_slot_max_approach_angle_rad:.2f}rad'
            )
        return True, 'pre-slot heading aligned before translation'

    def _build_pre_slot_target(
        self,
        robot_id: str,
        final_target: Pose,
        final_heading: float,
    ) -> Tuple[Optional[PoseStamped], str]:
        current = self._robot_pose(robot_id)
        if current is None:
            return None, f'no live pose for {robot_id} while building pre-slot'

        with self.lock:
            other_poses = {
                other_id: self._copy_pose(view.pose)
                for other_id, view in self.robots.items()
                if other_id != robot_id
                and view.pose_ready
                and view.localization_ready
            }

        current_yaw = self._yaw_from_quaternion(current.orientation)
        clear_candidates: List[Tuple[float, float, float, Pose]] = []
        distance = self.pre_slot_distance_m
        candidate_distances: List[float] = []
        while distance + 1e-9 >= self.pre_slot_min_distance_m:
            candidate_distances.append(max(0.0, distance))
            distance -= self.pre_slot_distance_step_m
        if not candidate_distances or candidate_distances[-1] > 1e-6:
            candidate_distances.append(0.0)

        for entry_distance in candidate_distances:
            candidate = Pose()
            candidate.position.x = (
                float(final_target.position.x)
                - entry_distance * math.cos(final_heading)
            )
            candidate.position.y = (
                float(final_target.position.y)
                - entry_distance * math.sin(final_heading)
            )
            candidate.position.z = 0.0
            candidate.orientation = self._quaternion_from_yaw(final_heading)

            blocked = any(
                self._distance(candidate, other_pose) < self.pre_slot_clearance_m
                for other_pose in other_poses.values()
            )
            if blocked:
                continue

            dx = float(candidate.position.x) - float(current.position.x)
            dy = float(candidate.position.y) - float(current.position.y)
            travel_distance = math.hypot(dx, dy)
            if travel_distance <= 1e-6:
                approach_turn = 0.0
            else:
                approach_heading = math.atan2(dy, dx)
                approach_turn = abs(
                    self._angle_difference(approach_heading, current_yaw)
                )

            # Tuple order makes it easy to prefer a collision-clear candidate
            # that is reachable without a reverse-facing/sharp first turn. Among
            # equally easy entries, retain the longest straight final segment.
            clear_candidates.append(
                (approach_turn, -entry_distance, travel_distance, candidate)
            )

        if not clear_candidates:
            return None, (
                f'{robot_id} has no collision-clear adaptive entry between '
                f'the final target and {self.pre_slot_distance_m:.2f}m behind it'
            )

        within_turn_limit = [
            item
            for item in clear_candidates
            if item[0] <= self.pre_slot_max_approach_angle_rad
        ]
        if within_turn_limit:
            selected_item = min(within_turn_limit, key=lambda item: item[1])
            requires_heading_alignment = False
        else:
            # V6.7 may still use the best collision-clear geometry, but it is never
            # dispatched as one sharp translation. The stage executor first aligns
            # the robot to the approach heading, then sends the pre-slot goal.
            selected_item = min(
                clear_candidates,
                key=lambda item: (item[0], item[2]),
            )
            requires_heading_alignment = True

        approach_turn, neg_entry_distance, travel_distance, selected = selected_item
        entry_distance = -neg_entry_distance
        stamped = self._stamped(selected)
        with self.lock:
            self.pre_slot_targets[robot_id] = self._copy_pose_stamped(stamped)
        if requires_heading_alignment:
            self.get_logger().warning(
                'F2 V6.7 ADAPTIVE ENTRY REQUIRES HEADING ALIGNMENT | '
                f'robot={robot_id} | required_turn={approach_turn:.3f}rad | '
                f'limit={self.pre_slot_max_approach_angle_rad:.3f}rad'
            )
        self.get_logger().info(
            f'F2 ADAPTIVE ENTRY SELECTED | robot={robot_id} | '
            f'distance_to_final={entry_distance:.2f}m | '
            f'current_to_entry={travel_distance:.2f}m | '
            f'initial_turn={approach_turn:.2f}rad | '
            f'max_preferred_turn={self.pre_slot_max_approach_angle_rad:.2f}rad'
        )
        return stamped, ''

    def _finalization_handoff_geometry(
        self,
        follower_id: str,
        predecessor_id: str,
        final_heading: float,
    ) -> Tuple[bool, str]:
        """Return whether a downstream follower can safely keep moving."""
        predecessor = self._robot_pose(predecessor_id)
        follower = self._robot_pose(follower_id)
        if predecessor is None or follower is None:
            return False, 'live_pose_missing'

        with self.lock:
            follower_view = self.robots.get(follower_id)
            predecessor_view = self.robots.get(predecessor_id)
            follower_physical_ready = bool(
                self.physical_ready.get(follower_id, False)
            )
            predecessor_physical_ready = bool(
                self.physical_ready.get(predecessor_id, False)
            )
            follower_physical_state = self.physical_state.get(
                follower_id, 'UNKNOWN'
            )
            predecessor_physical_state = self.physical_state.get(
                predecessor_id, 'UNKNOWN'
            )
            follower_ticket = self.current_tickets.get(follower_id)
            released = follower_id in self.released_followers

        if not released:
            return False, 'not_released'
        if follower_view is None or predecessor_view is None:
            return False, 'fleet_view_missing'
        if not follower_view.pose_ready or not predecessor_view.pose_ready:
            return False, 'pose_not_ready'
        if (
            not follower_view.localization_ready
            or not predecessor_view.localization_ready
        ):
            return False, 'localization_not_ready'
        if not follower_physical_ready or not predecessor_physical_ready:
            return False, 'physical_ready_false'
        if (
            follower_physical_state != 'STABLE'
            or predecessor_physical_state != 'STABLE'
        ):
            return False, (
                f'physical={predecessor_physical_state}/'
                f'{follower_physical_state}'
            )
        follower_token = self._navigation_state_token(
            follower_view.navigation_state
        )
        predecessor_token = self._navigation_state_token(
            predecessor_view.navigation_state
        )
        if (
            follower_token in self.unsafe_navigation_states
            or predecessor_token in self.unsafe_navigation_states
        ):
            return False, (
                f'navigation={predecessor_token}/{follower_token}'
            )
        if (
            follower_ticket is None
            or follower_ticket.result_event.is_set()
            or not (
                follower_ticket.label.startswith('follow_')
                or follower_ticket.label.startswith('depart_follow_')
            )
        ):
            return False, 'live_follow_front_action_missing'

        dx = float(predecessor.position.x) - float(follower.position.x)
        dy = float(predecessor.position.y) - float(follower.position.y)
        separation = math.hypot(dx, dy)
        longitudinal = dx * math.cos(final_heading) + dy * math.sin(final_heading)
        lateral = abs(-dx * math.sin(final_heading) + dy * math.cos(final_heading))
        minimum_clearance = max(
            self.pre_slot_clearance_m,
            self.spacing_m * self.finalization_handoff_min_clearance_fraction,
        )
        if separation < minimum_clearance:
            return False, (
                f'clearance={separation:.2f}m<{minimum_clearance:.2f}m'
            )
        if longitudinal < self.finalization_handoff_min_longitudinal_m:
            return False, (
                f'longitudinal={longitudinal:.2f}m<'
                f'{self.finalization_handoff_min_longitudinal_m:.2f}m'
            )
        if lateral > self.finalization_handoff_max_lateral_m:
            return False, (
                f'lateral={lateral:.2f}m>'
                f'{self.finalization_handoff_max_lateral_m:.2f}m'
            )
        return True, (
            f'clearance={separation:.2f}m, longitudinal={longitudinal:.2f}m, '
            f'lateral={lateral:.2f}m'
        )

    def _refresh_finalization_continuation_robots(
        self,
        active_robot_id: str,
        *,
        log_transition: bool = False,
    ) -> Set[str]:
        with self.lock:
            order = list(self.ordered_robots)
            previous = set(self.finalization_continuation_robots)
            final_heading = self.finalization_handoff_heading
            strict_stage = self.strict_finalization_stage_active

        if (
            strict_stage
            or not self.finalization_handoff_enabled
            or final_heading is None
            or active_robot_id not in order
        ):
            safe: Set[str] = set()
            reasons: Dict[str, str] = {}
        else:
            active_index = order.index(active_robot_id)
            safe = set()
            reasons = {}
            # Preserve only the immediate downstream chain. For three robots this
            # means Robot 3 may keep following Robot 2 while Robot 2 finalizes.
            for follower_index in range(active_index + 1, len(order)):
                follower_id = order[follower_index]
                predecessor_id = order[follower_index - 1]
                is_safe, reason = self._finalization_handoff_geometry(
                    follower_id,
                    predecessor_id,
                    final_heading,
                )
                reasons[follower_id] = reason
                if not is_safe:
                    break
                safe.add(follower_id)

        with self.lock:
            self.finalization_continuation_robots = set(safe)

        if log_transition and safe != previous:
            self.get_logger().warning(
                'F2 FINALIZATION HANDOFF SET UPDATED | '
                f'active={active_robot_id} | preserved={sorted(safe)} | '
                f'previous={sorted(previous)} | reasons={reasons}'
            )
        return safe

    def _finalization_handoff_tick(self, active_robot_id: str) -> None:
        if not self.finalization_handoff_enabled:
            return
        with self.lock:
            release_distance = self.finalization_handoff_release_distance
            handoff_ready = self.finalization_handoff_ready
            strict_stage = self.strict_finalization_stage_active
        if strict_stage:
            # V6.7: once staged slot finalization begins, do not refresh downstream
            # follow goals. The hold owner keeps them stopped until the predecessor
            # is confirmed, eliminating Robot-3 motion while Robot-2 is aligning.
            self._refresh_finalization_continuation_robots(
                active_robot_id,
                log_transition=True,
            )
            return
        if handoff_ready and release_distance > 0.0:
            self._release_ready_followers(release_distance)
        self._refresh_finalization_continuation_robots(
            active_robot_id,
            log_transition=True,
        )
        self._update_released_followers(
            force=False,
            exclude_robots={active_robot_id},
        )

    def _wait_for_finalization_handoff(
        self,
        release_distance: float,
        final_heading: float,
    ) -> bool:
        if not self.finalization_handoff_enabled:
            return True

        with self.lock:
            order = list(self.ordered_robots)
            self.finalization_handoff_heading = final_heading
            self.finalization_handoff_release_distance = release_distance
            self.finalization_handoff_ready = False
            self.finalization_continuation_robots.clear()
        followers = order[1:]
        if not followers:
            return True

        active_follower = followers[0]
        deadline = time.monotonic() + self.finalization_handoff_timeout_sec
        stable_since: Optional[float] = None
        self._set_phase(
            'FINALIZING_HANDOFF',
            (
                'Leader reached destination; preserving predecessor-following '
                'long enough for safe downstream release before staged slots'
            ),
        )

        while time.monotonic() < deadline:
            if self.cancel_event.is_set():
                return False
            if self._movement_is_held():
                self._synchronize_holds()
                time.sleep(self.control_period)
                continue

            self._release_ready_followers(release_distance)
            self._update_released_followers(force=False)
            safe = self._refresh_finalization_continuation_robots(
                active_follower,
                log_transition=True,
            )
            with self.lock:
                released = set(self.released_followers)
            downstream = set(followers[1:])
            ready = set(followers).issubset(released) and downstream.issubset(safe)
            now = time.monotonic()
            if ready:
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= self.finalization_handoff_stable_sec:
                    with self.lock:
                        self.finalization_handoff_ready = True
                    self.get_logger().warning(
                        'F2 FINALIZATION HANDOFF READY | '
                        f'active={active_follower} | preserved={sorted(safe)} | '
                        'downstream follower progression remains live.'
                    )
                    return True
            else:
                stable_since = None

            if now - self.finalization_handoff_last_log_wall >= 2.0:
                self.finalization_handoff_last_log_wall = now
                self.get_logger().info(
                    'F2 FINALIZATION HANDOFF WAIT | '
                    f'released={sorted(released)} | safe={sorted(safe)} | '
                    f'required_followers={followers}'
                )
            self._synchronize_holds()
            time.sleep(self.control_period)

        self.get_logger().warning(
            'F2 FINALIZATION HANDOFF TIMEOUT — SEQUENTIAL FALLBACK | '
            f'timeout={self.finalization_handoff_timeout_sec:.1f}s | '
            'the existing collision-clear pre-slot sequence remains authoritative.'
        )
        return True

    def _retire_stale_follow_ticket_for_finalization(
        self,
        robot_id: str,
    ) -> None:
        """Drop a terminal moving-formation ticket before a new slot stage."""
        with self.lock:
            ticket = self.route_style_paused_tickets.get(robot_id)
            if ticket is None:
                return
            stale_follow = (
                ticket.label.startswith('follow_')
                or ticket.label.startswith('depart_follow_')
            )
            if not stale_follow:
                return
            self.route_style_paused_tickets.pop(robot_id, None)
            if self.current_tickets.get(robot_id) is ticket:
                self.current_tickets.pop(robot_id, None)
            self.route_style_pause_failures.pop(robot_id, None)
            self.paused_by_f2.discard(robot_id)
            ticket.fleet_pause_requested = False
            ticket.fleet_pause_terminal = False
            ticket.fleet_pause_started_wall = None
        self.get_logger().warning(
            'F2 ROUTE-STYLE STALE FOLLOW TICKET RETIRED | '
            f'robot={robot_id} | previous_stage={ticket.label} | '
            'the sequential finalization stage will create its own fresh front goal'
        )

    def _activate_finalization_robot(self, robot_id: str, index: int) -> bool:
        self._retire_stale_follow_ticket_for_finalization(robot_id)
        self._refresh_finalization_continuation_robots(
            robot_id,
            log_transition=True,
        )
        with self.lock:
            self.finalization_hold_active = True
            self.finalization_active_robot = robot_id
            self.finalization_hold_reason = (
                f'ORDERED_FINALIZATION_WITH_SAFE_HANDOFF active={robot_id} '
                f'slot={index}'
            )
            self.finalization_stage = f'{robot_id}:slot_{index}'
            self.hold_clear_since_wall = None
        self._synchronize_holds()

        deadline = time.monotonic() + self.follower_retry_ready_timeout_sec
        while time.monotonic() < deadline:
            if self.cancel_event.is_set():
                return False
            self._synchronize_holds()
            with self.lock:
                still_paused = robot_id in self.paused_by_f2
                view = self.robots.get(robot_id)
                ready = (
                    view is not None
                    and self.all_agents_ready
                    and self.ownership_confirmed
                    and self.fleet_mode == 'FORMATION'
                    and self.fleet_formation == 'COLUMN'
                    and self.fleet_mission_id == self.mission_id
                    and view.pose_ready
                    and view.localization_ready
                )
                token = (
                    self._navigation_state_token(view.navigation_state)
                    if view is not None
                    else 'UNKNOWN'
                )
                ticket = self.current_tickets.get(robot_id)
                has_live_front_action = (
                    ticket is not None
                    and not ticket.result_event.is_set()
                    and not ticket.fleet_pause_requested
                )
            if not ready or token in self.unsafe_navigation_states:
                return False
            if not still_paused and (
                token not in {'PAUSED', 'PAUSING', 'CANCELING'}
                or not has_live_front_action
            ):
                return True
            time.sleep(0.10)
        return False

    def _follower_retry_allowed(
        self,
        robot_id: str,
        ticket: GoalTicket,
        retry_attempt: int,
    ) -> Tuple[bool, str]:
        retryable_terminal = ticket.status == GoalStatus.STATUS_ABORTED
        retryable_local_timeout = bool(ticket.local_timeout_reason) and (
            ticket.status
            in {
                GoalStatus.STATUS_UNKNOWN,
                GoalStatus.STATUS_CANCELED,
                GoalStatus.STATUS_ABORTED,
            }
        )
        if not retryable_terminal and not retryable_local_timeout:
            return False, ticket.error or (
                f'{robot_id} {ticket.label} ended with non-retryable '
                f'status={ticket.status}'
            )
        if retry_attempt >= self.follower_finalization_retry_count:
            return False, (
                f'{robot_id} exhausted {self.follower_finalization_retry_count} '
                f'guarded retry attempt(s) for {ticket.label}'
            )

        with self.lock:
            view = self.robots.get(robot_id)
            ownership_ok = (
                self.ownership_confirmed
                and self.fleet_mode == 'FORMATION'
                and self.fleet_formation == 'COLUMN'
                and self.fleet_mission_id == self.mission_id
            )
            if view is None:
                return False, f'No fleet state exists for follower {robot_id}'
            ready = (
                self.all_agents_ready
                and view.pose_ready
                and view.localization_ready
            )
            token = self._navigation_state_token(view.navigation_state)

        if not ownership_ok:
            return False, 'Fleet COLUMN ownership was lost before follower retry'
        if not ready:
            return False, (
                f'{robot_id} retry rejected because fleet/localization readiness '
                'is unhealthy'
            )
        if token in self.unsafe_navigation_states:
            return False, (
                f'{robot_id} retry rejected while navigation state is {token}'
            )
        return True, ''

    def _wait_for_follower_retry_ready(self, robot_id: str) -> bool:
        deadline = time.monotonic() + self.follower_retry_ready_timeout_sec
        terminal_or_idle = {
            'ABORTED', 'CANCELED', 'IDLE', 'UNKNOWN', 'SUCCEEDED'
        }
        while time.monotonic() < deadline:
            if self.cancel_event.is_set():
                return False
            with self.lock:
                view = self.robots.get(robot_id)
                ownership_ok = (
                    self.ownership_confirmed
                    and self.fleet_mode == 'FORMATION'
                    and self.fleet_formation == 'COLUMN'
                    and self.fleet_mission_id == self.mission_id
                )
                if view is None:
                    return False
                ready = (
                    self.all_agents_ready
                    and ownership_ok
                    and view.pose_ready
                    and view.localization_ready
                )
                token = self._navigation_state_token(view.navigation_state)
            if not ready or token in self.unsafe_navigation_states:
                return False
            if token in terminal_or_idle:
                return True
            self._synchronize_holds()
            time.sleep(0.10)
        return False

    def _wait_follower_retry_backoff(self) -> bool:
        deadline = time.monotonic() + self.follower_retry_backoff_sec
        while time.monotonic() < deadline:
            if self.cancel_event.is_set():
                return False
            self._synchronize_holds()
            time.sleep(0.10)
        return True

    def _verify_exact_final_slot_v6_10(
        self,
        robot_id: str,
        target: PoseStamped,
        label: str,
    ) -> Tuple[bool, str]:
        if self._pose_target_accepted(robot_id, target.pose):
            actual = self._robot_pose(robot_id)
            pos_err, yaw_err = (0.0, 0.0) if actual is None else self._pose_errors(
                actual, target.pose
            )
            self.get_logger().warning(
                'F2 V6.10 FINAL SLOT VERIFIED | '
                f'robot={robot_id} | label={label} | '
                f'position_error={pos_err:.3f}m | yaw_error={yaw_err:.3f}rad'
            )
            return True, 'exact Fleet final slot verified'

        for correction in range(1, self.final_slot_exact_corrections_v6_10 + 1):
            actual = self._robot_pose(robot_id)
            if actual is None:
                return False, f'{robot_id} lost live pose during final-slot verification'
            pos_err, yaw_err = self._pose_errors(actual, target.pose)
            self.get_logger().warning(
                'F2 V6.10 FINAL SLOT VERIFY | '
                f'robot={robot_id} | label={label} | attempt={correction}/'
                f'{self.final_slot_exact_corrections_v6_10} | '
                f'position_error={pos_err:.3f}m | yaw_error={yaw_err:.3f}rad'
            )
            if (
                pos_err <= self.follower_pose_accept_position_m
                and yaw_err > self.follower_pose_accept_yaw_rad
            ):
                desired_yaw = self._yaw_from_quaternion(target.pose.orientation)
                ok, reason = self._execute_heading_alignment(
                    robot_id,
                    desired_yaw,
                    f'{label}_exact_heading_{correction}',
                    f'FINALIZING_{robot_id.upper()}_FINAL_HEADING_ALIGN',
                )
                if not ok:
                    return False, reason
            else:
                ok, reason = self._execute_pre_spin_v6_10(
                    robot_id,
                    target,
                    f'{label}_exact_correction_{correction}',
                    f'FINALIZING_{robot_id.upper()}_EXACT_PRE_SPIN',
                )
                if not ok:
                    return False, reason
                self.get_logger().warning(
                    'F2 V6.10 FINAL SLOT CORRECTION | '
                    f'robot={robot_id} | label={label} | '
                    f'attempt={correction}/{self.final_slot_exact_corrections_v6_10} | '
                    'resending exact anchored final target'
                )
                self._record_target(robot_id, target)
                ticket = self._send_goal(
                    robot_id, target, f'{label}_exact_correction_{correction}'
                )
                ok, reason = self._wait_for_ticket(
                    ticket, self.final_slot_timeout_sec, monitor_progress=True
                )
                if not ok and not self._pose_target_accepted(robot_id, target.pose):
                    return False, reason

            if self._pose_target_accepted(robot_id, target.pose):
                actual = self._robot_pose(robot_id)
                pos_err, yaw_err = (0.0, 0.0) if actual is None else self._pose_errors(
                    actual, target.pose
                )
                self.get_logger().warning(
                    'F2 V6.10 FINAL SLOT VERIFIED | '
                    f'robot={robot_id} | label={label} | '
                    f'position_error={pos_err:.3f}m | yaw_error={yaw_err:.3f}rad | '
                    f'correction={correction}'
                )
                return True, 'exact Fleet final slot verified after correction'

        actual = self._robot_pose(robot_id)
        if actual is None:
            return False, f'{robot_id} final-slot verification ended without live pose'
        pos_err, yaw_err = self._pose_errors(actual, target.pose)
        return False, (
            f'{robot_id} {label} Nav2 succeeded but exact Fleet slot was not met; '
            f'position_error={pos_err:.3f}m (limit={self.follower_pose_accept_position_m:.3f}m), '
            f'yaw_error={yaw_err:.3f}rad (limit={self.follower_pose_accept_yaw_rad:.3f}rad)'
        )

    def _execute_follower_stage(
        self,
        robot_id: str,
        target: PoseStamped,
        label: str,
        timeout_sec: float,
        adaptive_final_target: Optional[Pose] = None,
        adaptive_final_heading: Optional[float] = None,
    ) -> Tuple[bool, str]:
        active_target = self._copy_pose_stamped(target)
        if self._pose_target_accepted(robot_id, active_target.pose):
            self._record_target(robot_id, active_target)
            return True, 'pose already within target tolerance'

        retry_attempt = 0
        while True:
            if self.cancel_event.is_set():
                return False, f'{robot_id} {label} canceled by fleet request'

            if (
                adaptive_final_target is not None
                and self._pose_target_accepted(robot_id, adaptive_final_target)
            ):
                self._record_target(
                    robot_id, self._stamped(adaptive_final_target)
                )
                self.get_logger().warning(
                    'F2 PRE-SLOT BYPASSED BY LIVE FINAL-POSE ACCEPTANCE | '
                    f'robot={robot_id} | label={label} | '
                    'the follower is already within the anchored final slot'
                )
                return True, 'anchored final slot already satisfied'

            if retry_attempt > 0 and adaptive_final_target is not None:
                if adaptive_final_heading is None:
                    return False, f'{robot_id} adaptive entry heading is missing'
                rebuilt, rebuild_reason = self._build_pre_slot_target(
                    robot_id,
                    adaptive_final_target,
                    adaptive_final_heading,
                )
                if rebuilt is None:
                    return False, rebuild_reason
                active_target = rebuilt
                if self._pose_target_accepted(robot_id, active_target.pose):
                    self._record_target(robot_id, active_target)
                    return True, 'recomputed adaptive entry already satisfied'

            if adaptive_final_target is not None:
                aligned, alignment_reason = self._ensure_pre_slot_approach_alignment(
                    robot_id,
                    active_target,
                    label,
                )
                if not aligned:
                    return False, alignment_reason

            pre_spin_ok, pre_spin_reason = self._execute_pre_spin_v6_10(
                robot_id,
                active_target,
                label,
                f'FINALIZING_{robot_id.upper()}_PRE_SPIN',
            )
            if not pre_spin_ok:
                return False, pre_spin_reason

            if not self.router_client.wait_for_server(
                timeout_sec=self.router_wait_timeout_sec
            ):
                return False, (
                    f'Router action unavailable during {robot_id} {label}: '
                    f'{self.router_action_name}'
                )

            if not self._wait_for_finalization_resume_barrier(
                robot_id,
                f'dispatch_{label}',
            ):
                return False, (
                    f'{robot_id} {label} canceled while waiting for the '
                    'finalization resume barrier'
                )

            self._record_target(robot_id, active_target)
            suffix = '' if retry_attempt == 0 else f'_retry_{retry_attempt}'
            ticket = self._send_goal(robot_id, active_target, f'{label}{suffix}')
            ok, reason = self._wait_for_ticket(
                ticket,
                timeout_sec,
                monitor_progress=True,
            )
            if ok:
                if str(label).startswith('final_slot_'):
                    return self._verify_exact_final_slot_v6_10(
                        robot_id, active_target, label
                    )
                return True, 'succeeded'

            if (
                adaptive_final_target is not None
                and self._pose_target_accepted(robot_id, adaptive_final_target)
            ):
                self._record_target(
                    robot_id, self._stamped(adaptive_final_target)
                )
                self.get_logger().warning(
                    'F2 FOLLOWER FINAL POSE-ACCEPTED DURING PRE-SLOT STAGE | '
                    f'robot={robot_id} | label={label} | status={ticket.status}'
                )
                return True, 'anchored final slot accepted during pre-slot stage'

            if self._pose_target_accepted(robot_id, active_target.pose):
                actual = self._robot_pose(robot_id)
                position_error = 0.0
                yaw_error = 0.0
                if actual is not None:
                    position_error, yaw_error = self._pose_errors(
                        actual, active_target.pose
                    )
                self.get_logger().warning(
                    f'F2 FOLLOWER POSE-ACCEPTED AFTER NAV2 RESULT | '
                    f'robot={robot_id} | label={label} | '
                    f'status={ticket.status} | '
                    f'position_error={position_error:.3f}m | '
                    f'yaw_error={yaw_error:.3f}rad'
                )
                return True, 'pose accepted after non-success Nav2 result'

            retry_ok, retry_reason = self._follower_retry_allowed(
                robot_id, ticket, retry_attempt
            )
            if not retry_ok:
                return False, retry_reason or reason

            retry_attempt += 1
            with self.lock:
                self.follower_retry_attempts[robot_id] = retry_attempt
                self.retry_hold_active = True
                self.retry_hold_robot = robot_id
                self.retry_hold_reason = (
                    f'Follower retry {retry_attempt}/'
                    f'{self.follower_finalization_retry_count}: '
                    f'{reason or ticket.error}'
                )

            self._set_phase(
                'FOLLOWER_RETRY_HOLD',
                (
                    f'{robot_id} {label} ended transiently; other follower '
                    f'remains held while retry {retry_attempt}/'
                    f'{self.follower_finalization_retry_count} is prepared'
                ),
            )
            self._synchronize_holds()

            if not self._wait_for_follower_retry_ready(robot_id):
                return False, (
                    f'{robot_id} did not return to a safe retry-ready state '
                    f'for {label}'
                )
            if not self._wait_follower_retry_backoff():
                return False, f'fleet cancel received during {robot_id} retry'

            with self.lock:
                self.retry_hold_active = False
                self.retry_hold_reason = ''
                self.retry_hold_robot = ''
                self.hold_clear_since_wall = None
            self._synchronize_holds()
            self._set_phase(
                f'FINALIZING_{robot_id.upper()}_RETRY',
                (
                    f'{robot_id} retry {retry_attempt}/'
                    f'{self.follower_finalization_retry_count} for {label}; '
                    'adaptive entry is recomputed from the latest live pose'
                ),
            )

    def _wait_finalization_settle(self) -> bool:
        deadline = time.monotonic() + self.finalization_settle_sec
        while time.monotonic() < deadline:
            if self.cancel_event.is_set():
                return False
            self._synchronize_holds()
            time.sleep(0.10)
        return True

    def _clear_finalization_hold(self) -> None:
        with self.lock:
            self.finalization_hold_active = False
            self.finalization_active_robot = ''
            self.finalization_hold_reason = ''
            self.finalization_stage = ''
            self.finalization_continuation_robots.clear()
            self.strict_finalization_stage_active = False
            self.hold_clear_since_wall = None
        self._synchronize_holds()

    def _update_released_followers(
        self,
        force: bool,
        exclude_robots: Optional[Set[str]] = None,
    ) -> None:
        excluded = set(exclude_robots or set())
        if self.trail_convoy_enabled_v6_11:
            self._update_trail_followers_v6_11(force, excluded)
            return
        with self.lock:
            coupled_active = self.coupled_column_enabled and self.coupled_mode_active
        if coupled_active:
            self._update_coupled_followers(force, excluded)
            return
        with self.lock:
            order = list(self.ordered_robots)
            spacing = float(self.spacing_m)
            released = set(self.released_followers)

        updates_sent = 0
        for index in range(1, len(order)):
            if updates_sent >= self.follower_updates_per_cycle:
                break

            predecessor_id = order[index - 1]
            follower_id = order[index]
            if follower_id not in released or follower_id in excluded:
                continue

            with self.lock:
                follower_view = self.robots.get(follower_id)
                follower_state = (
                    self._navigation_state_token(follower_view.navigation_state)
                    if follower_view is not None
                    else 'UNKNOWN'
                )
                guard_until = self.follower_update_guard_until.get(
                    follower_id, 0.0
                )
            if not force and time.monotonic() < guard_until:
                continue
            if (
                not force
                and follower_state
                in self.follower_update_skip_navigation_states
            ):
                continue

            predecessor = self._robot_pose(predecessor_id)
            if predecessor is None:
                continue

            if not force and follower_state == 'NAVIGATING':
                with self.lock:
                    previous_target = self.last_targets.get(follower_id)
                follower_pose = self._robot_pose(follower_id)
                if previous_target is not None and follower_pose is not None:
                    remaining_to_active_target = self._distance(
                        follower_pose, previous_target.pose
                    )
                    if (
                        remaining_to_active_target
                        > self.follower_active_target_hold_distance_m_v6_10
                    ):
                        # V6.10 avoids the V6.9 replacement storm: a follower that
                        # is still materially traversing its current segment keeps
                        # that path while the velocity governor paces predecessors.
                        continue

            heading = self._predecessor_heading(follower_id, predecessor)
            target_pose = self._slot_from_pose(predecessor, heading, spacing)
            target = self._stamped(target_pose)
            if not force and not self._target_needs_update(follower_id, target):
                continue
            spin_required, _, _, _, _ = self._pre_spin_decision_v6_10(
                follower_id, target
            )
            if spin_required:
                self._pace_upstream_for_pre_spin_v6_10(follower_id)
                pre_spin_ok, pre_spin_reason = self._execute_pre_spin_v6_10(
                    follower_id,
                    target,
                    f'follow_{predecessor_id}',
                    f'FOLLOW_{follower_id.upper()}_PRE_SPIN',
                )
                if not pre_spin_ok:
                    self.get_logger().warning(
                        'F2 V6.10 PRE-SPIN FOLLOW UPDATE SKIPPED | '
                        f'robot={follower_id} | reason={pre_spin_reason}'
                    )
                    continue
                predecessor_after_spin = self._robot_pose(predecessor_id)
                if predecessor_after_spin is not None:
                    heading = self._predecessor_heading(
                        follower_id, predecessor_after_spin
                    )
                    target = self._stamped(
                        self._slot_from_pose(
                            predecessor_after_spin, heading, spacing
                        )
                    )
            self._record_target(follower_id, target)
            self._send_goal(follower_id, target, f'follow_{predecessor_id}')
            updates_sent += 1

    def _target_needs_update(self, robot_id: str, target: PoseStamped) -> bool:
        with self.lock:
            previous = self.last_targets.get(robot_id)
            elapsed = time.monotonic() - self.last_target_sent_wall[robot_id]
        if previous is None:
            return True
        if elapsed < self.follower_update_min_interval_sec:
            return False
        distance = self._distance(previous.pose, target.pose)
        yaw_error = abs(
            self._angle_difference(
                self._yaw_from_quaternion(previous.pose.orientation),
                self._yaw_from_quaternion(target.pose.orientation),
            )
        )
        return (
            distance >= self.follower_update_distance_m
            or yaw_error >= self.follower_update_yaw_rad
        )

    def _record_target(self, robot_id: str, target: PoseStamped) -> None:
        with self.lock:
            self.last_targets[robot_id] = self._copy_pose_stamped(target)
            self.last_target_sent_wall[robot_id] = time.monotonic()
        self._publish_targets()

    @staticmethod
    def _navigation_state_token(value: str) -> str:
        text = str(value).strip().upper()
        if not text:
            return 'UNKNOWN'
        return text.split('|', 1)[0].strip().split()[0]

    def _continuation_hold_state(
        self,
        robot_id: str,
    ) -> Tuple[bool, str, bool]:
        """Return hold-active, reason, and whether the hold is timeout-bounded."""
        with self.lock:
            fleet_paused = self.fleet_paused or self.fleet_mode == 'PAUSED'
            view = self.robots.get(robot_id)
            if fleet_paused:
                return True, 'USER_FLEET_PAUSE', False
            if (
                self.atomic_phase_lock_active
                and robot_id in self.fleet_operator_pause_cohort
            ):
                return True, 'FLEET_OPERATOR_FRONT_ACTION_PAUSE_RESUME', False
            if robot_id in self.route_style_paused_tickets:
                return True, 'LEGACY_FLEET_FRONT_ACTION_PAUSED', False
            if robot_id in self.paused_by_f2:
                return True, 'F2_ROUTER_PAUSE', False
            if view is None:
                return True, 'FLEET_STATE_MISSING', True
            if not view.pose_ready:
                return True, 'POSE_NOT_READY', True
            if not view.localization_ready:
                return True, 'LOCALIZATION_NOT_READY', True
            token = self._navigation_state_token(view.navigation_state)
            if token in self.unsafe_navigation_states:
                return True, token, True
        return False, '', False

    def _unsafe_robots(self) -> Set[str]:
        unsafe: Set[str] = set()
        with self.lock:
            for robot_id, view in self.robots.items():
                if not view.pose_ready or not view.localization_ready:
                    unsafe.add(robot_id)
                    continue
                token = self._navigation_state_token(view.navigation_state)
                if token in self.unsafe_navigation_states:
                    unsafe.add(robot_id)
        return unsafe

    def _finish_atomic_resume_transaction(
        self,
        cohort: List[str],
        detail: str,
    ) -> None:
        with self.lock:
            self.atomic_resume_active = False
            self.atomic_resume_dispatched = False
            self.atomic_resume_gate_release_dispatched = False
            self.atomic_phase_lock_active = False
            self.fleet_front_pause_active = False
            self.fleet_front_resume_clear_since_wall = None
            self.atomic_pause_complete = False
            self.coordinated_pause_complete = False
            self.atomic_resume_ready_since_wall = None
            self.atomic_resume_gate_prepare_started_wall = None
            self.atomic_resume_gate_ready_started_wall = None
            self.atomic_resume_gate_release_started_wall = None
            self.atomic_resume_required_order = []
            self.atomic_resume_dispatch_index = 0
            self.atomic_resume_current_robot = ''
            self.atomic_resume_current_dispatch_wall = None
            self.atomic_resume_current_stable_since_wall = None
            self.atomic_resume_current_recovery_hold_started_wall = None
            self.atomic_resume_current_recovery_hold_reason = ''
            self.atomic_resume_dispatched_robots.clear()
            self.atomic_resume_followers_released = False
            self.fleet_operator_pause_cohort = []
            self.fleet_operator_passive_holds.clear()
            self.fleet_operator_pause_tickets.clear()
            self.fleet_operator_pause_requested.clear()
            self.fleet_operator_paused_robots.clear()
            self.fleet_operator_pause_started_wall = None
            self.fleet_operator_pause_failures.clear()
            self.fleet_operator_resumed_robots.clear()
            self.hold_reason = ''
            if (
                self.active
                and not self.phase.startswith('FINALIZING')
                and self.phase not in {
                    'LEADER_RETRY_HOLD', 'FOLLOWER_RETRY_HOLD'
                }
            ):
                self.phase = 'MOVING'
                self.detail = detail
        self.get_logger().warning(
            'F2 FLEET RESUME TRANSACTION COMPLETE | '
            f'cohort={cohort} | {detail}'
        )

    def _normal_resume_abort_reason(
        self,
        robot_id: str,
    ) -> str:
        """Return a terminal safety reason for an already-dispatched robot."""
        with self.lock:
            view = self.robots.get(robot_id)
            physical_ready = bool(self.physical_ready.get(robot_id, False))
            physical_state = self.physical_state.get(robot_id, 'UNKNOWN')
            navigation_token = (
                self._navigation_state_token(view.navigation_state)
                if view is not None
                else 'FLEET_STATE_MISSING'
            )
            pose_ready = bool(view.pose_ready) if view is not None else False
            localization_ready = (
                bool(view.localization_ready) if view is not None else False
            )

        if not pose_ready:
            return 'pose_not_ready'
        if not localization_ready:
            return 'localization_not_ready'
        if not physical_ready:
            return 'physical_stability_ready=false'
        if physical_state != 'STABLE':
            if (
                physical_state == 'TILT_WARNING'
                and not self.fleet_normal_resume_abort_on_warning
            ):
                return ''
            return f'physical_state={physical_state}'
        if navigation_token in self.unsafe_navigation_states:
            return f'navigation_state={navigation_token}'
        return ''

    def _abort_sequential_normal_resume(
        self,
        reason: str,
    ) -> None:
        with self.lock:
            cohort = list(self.atomic_resume_cohort)
            dispatched = sorted(self.atomic_resume_dispatched_robots)
        full_reason = (
            'sequential_normal_nav2_resume_failed: '
            f'{reason}; cohort={cohort}; dispatched={dispatched}'
        )
        self.get_logger().error(
            'F2 SEQUENTIAL NORMAL NAV2 RESUME ABORT | '
            f'{full_reason}'
        )
        # _fail_mission cancels every current and still-paused front action,
        # releases Fleet ownership and publishes a terminal FAILED state.
        self._fail_mission(full_reason)

    def _operator_resume_recovery_hold_reason(
        self,
        robot_id: str,
    ) -> str:
        """Return a bounded non-terminal recovery reason during Fleet resume.

        PHYSICAL_RECOVERY_HOLD preserves the same front action while motion is
        blocked. SYNC_WAIT is a temporary recovery-cohort barrier. These states
        are continuation states, not mission failures.
        """
        with self.lock:
            view = self.robots.get(robot_id)
            physical_ready = bool(self.physical_ready.get(robot_id, False))
            physical_state = self.physical_state.get(robot_id, 'UNKNOWN')
            navigation_token = (
                self._navigation_state_token(view.navigation_state)
                if view is not None
                else 'FLEET_STATE_MISSING'
            )
            pose_ready = bool(view.pose_ready) if view is not None else False
            localization_ready = (
                bool(view.localization_ready) if view is not None else False
            )

        # A real tilt/physical instability must never be hidden by a recovery
        # token. Only STABLE or the known transient GT-stale condition may wait.
        if physical_state not in {'STABLE', 'GROUND_TRUTH_STALE'}:
            return ''
        if navigation_token in self.operator_resume_terminal_navigation_states:
            return ''
        if navigation_token in self.operator_resume_recovery_hold_states:
            return f'navigation_state={navigation_token}'
        if physical_state == 'GROUND_TRUTH_STALE':
            return 'physical_state=GROUND_TRUTH_STALE'
        if not pose_ready:
            return 'pose_not_ready'
        if not localization_ready:
            return 'localization_not_ready'
        if not physical_ready:
            return 'physical_stability_ready=false'
        return ''

    def _operator_resume_abort_reason(
        self,
        robot_id: str,
    ) -> str:
        """Return only a terminal safety reason for a resumed cohort member."""
        with self.lock:
            view = self.robots.get(robot_id)
            physical_ready = bool(self.physical_ready.get(robot_id, False))
            physical_state = self.physical_state.get(robot_id, 'UNKNOWN')
            navigation_token = (
                self._navigation_state_token(view.navigation_state)
                if view is not None
                else 'FLEET_STATE_MISSING'
            )
            pose_ready = bool(view.pose_ready) if view is not None else False
            localization_ready = (
                bool(view.localization_ready) if view is not None else False
            )

        # Preserve hard physical fail-closed behavior. GT-stale is transient and
        # is handled by the bounded recovery continuation path.
        if physical_state != 'STABLE':
            if physical_state == 'GROUND_TRUTH_STALE':
                return ''
            if (
                physical_state == 'TILT_WARNING'
                and not self.fleet_normal_resume_abort_on_warning
            ):
                return ''
            return f'physical_state={physical_state}'

        if navigation_token in self.operator_resume_recovery_hold_states:
            return ''
        if navigation_token in self.operator_resume_terminal_navigation_states:
            return f'navigation_state={navigation_token}'
        if not pose_ready:
            return 'pose_not_ready'
        if not localization_ready:
            return 'localization_not_ready'
        if not physical_ready:
            return 'physical_stability_ready=false'
        return ''

    def _abort_operator_front_resume(
        self,
        reason: str,
    ) -> None:
        with self.lock:
            cohort = list(self.fleet_operator_pause_cohort)
            resumed = sorted(self.fleet_operator_resumed_robots)
            current_robot = self.atomic_resume_current_robot
        full_reason = (
            'preserved_front_operator_resume_failed: '
            f'{reason}; cohort={cohort}; resumed={resumed}; '
            f'current={current_robot or "none"}'
        )
        self.get_logger().error(
            'F2 PRESERVED FRONT OPERATOR RESUME ABORT | '
            f'{full_reason}'
        )
        self._fail_mission(full_reason)

    def _handle_atomic_fleet_resume(
        self,
        *,
        route_paused: Dict[str, GoalTicket],
        front_pause_active: bool,
        pause_complete: bool,
        desired_nonfleet_paused: Set[str],
        now: float,
    ) -> bool:
        """Resume the same router front actions via operator resume requests.

        The route_paused argument is retained for call-site compatibility but
        must remain empty in V6. Fleet pause never cancels the complete action.
        The router owns backend cancellation, RESUME_WAIT, fresh-plan restart and
        stale-command invalidation inside the preserved action.
        """
        del route_paused

        with self.lock:
            clear_since = self.fleet_front_resume_clear_since_wall
            ownership_ready = (
                self.active
                and self.ownership_confirmed
                and self.fleet_mode == 'FORMATION'
                and self.fleet_formation == 'COLUMN'
                and self.fleet_mission_id == self.mission_id
                and self.all_agents_ready
            )
            if ownership_ready and clear_since is None:
                self.fleet_front_resume_clear_since_wall = now
                clear_since = now
            elif not ownership_ready:
                self.fleet_front_resume_clear_since_wall = None
                clear_since = None
            cohort = list(self.fleet_operator_pause_cohort)
            pause_tickets = dict(self.fleet_operator_pause_tickets)
            paused_robots = set(self.fleet_operator_paused_robots)

        stable_ready = (
            ownership_ready
            and pause_complete
            and clear_since is not None
            and (now - clear_since) >= self.hold_resume_confirmation_sec
        )

        if (
            front_pause_active
            and pause_complete
            and not cohort
            and not self.atomic_resume_active
        ):
            self._finish_atomic_resume_transaction(
                [],
                'no live preserved front action required operator resume',
            )
            return True

        if (
            self.atomic_pause_resume_enabled
            and cohort
            and stable_ready
            and not self.atomic_resume_active
        ):
            required_order: List[str] = []
            failures: Dict[str, str] = {}

            for robot_id in self._ordered_resume_candidates(set(cohort)):
                if robot_id in desired_nonfleet_paused:
                    failures[robot_id] = 'held by another F2 safety stage'
                    continue
                with self.lock:
                    ticket = pause_tickets.get(robot_id)
                    live_ticket = self.current_tickets.get(robot_id)
                    view = self.robots.get(robot_id)
                    navigation_token = (
                        self._navigation_state_token(view.navigation_state)
                        if view is not None
                        else 'FLEET_STATE_MISSING'
                    )
                if ticket is None:
                    failures[robot_id] = 'front_action_ticket_missing'
                    continue
                if (
                    not ticket.result_event.is_set()
                    and live_ticket is not ticket
                ):
                    failures[robot_id] = 'front_action_identity_changed'
                    continue
                if ticket.result_event.is_set():
                    if ticket.status == GoalStatus.STATUS_SUCCEEDED:
                        continue
                    failures[robot_id] = (
                        f'front_action_terminal_status={ticket.status}'
                    )
                    continue
                if navigation_token != 'PAUSED':
                    failures[robot_id] = (
                        f'expected_PAUSED_observed_{navigation_token}'
                    )
                    continue
                ready, ready_reason = self._resume_robot_is_ready(robot_id)
                if not ready:
                    failures[robot_id] = ready_reason
                    continue
                required_order.append(robot_id)

            if failures:
                if (
                    now - self.atomic_resume_pending_last_log_wall
                    >= self.atomic_resume_pending_log_period_sec
                ):
                    with self.lock:
                        self.atomic_resume_pending_last_log_wall = now
                        self.phase = 'FLEET_WAITING_OPERATOR_RESUME_READY'
                        self.detail = (
                            'Waiting for preserved front actions to remain PAUSED '
                            f'and ready for operator resume: {failures}'
                        )
                    self.get_logger().warning(
                        'F2 PRESERVED FRONT RESUME READY WAIT | '
                        f'failures={failures}'
                    )
                return True

            with self.lock:
                self.atomic_resume_active = True
                self.atomic_resume_dispatched = False
                self.atomic_resume_cohort = list(cohort)
                self.atomic_resume_tickets = {
                    robot_id: pause_tickets[robot_id]
                    for robot_id in required_order
                }
                self.atomic_resume_targets = {
                    robot_id: self._copy_pose_stamped(
                        pause_tickets[robot_id].target
                    )
                    for robot_id in required_order
                }
                self.atomic_resume_synthetic_reached.clear()
                self.atomic_resume_gate_required = set(required_order)
                self.atomic_resume_required_order = list(required_order)
                self.atomic_resume_dispatch_index = 0
                self.atomic_resume_current_robot = ''
                self.atomic_resume_current_dispatch_wall = None
                self.atomic_resume_current_stable_since_wall = None
                self.atomic_resume_current_recovery_hold_started_wall = None
                self.atomic_resume_current_recovery_hold_reason = ''
                self.atomic_resume_dispatched_robots.clear()
                self.atomic_resume_followers_released = False
                self.fleet_operator_resumed_robots.clear()
                self.atomic_resume_gate_token = ''
                self.atomic_resume_gate_prepare_started_wall = now
                self.atomic_resume_gate_ready_started_wall = None
                self.atomic_resume_gate_release_started_wall = None
                self.atomic_resume_gate_release_dispatched = False
                self.atomic_resume_pending_last_log_wall = 0.0
                self.atomic_phase_lock_active = True
                self.phase = 'FLEET_RESUME_PRESERVED_FRONT_ACTIONS'
                self.detail = (
                    'Sequential operator resume armed; complete front actions '
                    'remain alive inside the router'
                )

            if not required_order:
                self._finish_atomic_resume_transaction(
                    cohort,
                    'all preserved front actions had already succeeded',
                )
                return True

            self.get_logger().warning(
                'F2 PRESERVED FRONT OPERATOR RESUME ARMED | '
                f'cohort={cohort} | required_order={required_order} | '
                'front_action_recreation=DISABLED | custom_fleet_ramp=DISABLED'
            )
            return True

        if not self.atomic_resume_active:
            if cohort and not stable_ready:
                with self.lock:
                    self.atomic_phase_lock_active = True
                    self.hold_reason = 'FLEET_OPERATOR_RESUME_PENDING'
                    self.detail = (
                        'Fleet resume accepted; waiting for preserved front '
                        'actions, ownership and readiness confirmation'
                    )
                return True
            return bool(front_pause_active or cohort or paused_robots)

        with self.lock:
            cohort = list(self.atomic_resume_cohort)
            required_order = list(self.atomic_resume_required_order)
            index = int(self.atomic_resume_dispatch_index)
            current_robot = self.atomic_resume_current_robot
            current_dispatch_wall = self.atomic_resume_current_dispatch_wall
            current_stable_since = self.atomic_resume_current_stable_since_wall
            tickets = dict(self.atomic_resume_tickets)
            resumed_robots = set(self.fleet_operator_resumed_robots)

        for robot_id in sorted(resumed_robots):
            abort_reason = self._operator_resume_abort_reason(robot_id)
            if abort_reason:
                self._abort_operator_front_resume(
                    f'robot={robot_id}; {abort_reason}'
                )
                return True

            ticket = tickets.get(robot_id)
            if (
                ticket is not None
                and ticket.result_event.is_set()
                and ticket.status != GoalStatus.STATUS_SUCCEEDED
            ):
                superseded, supersession_detail = (
                    self._resume_ticket_superseded_by_finalization(
                        robot_id, ticket
                    )
                )
                if superseded:
                    if robot_id not in self.atomic_resume_synthetic_reached:
                        with self.lock:
                            self.atomic_resume_synthetic_reached.add(robot_id)
                        self.get_logger().warning(
                            'F2 PRESERVED FRONT RESUMED TICKET SUPERSEDED | '
                            f'robot={robot_id} | {supersession_detail} | '
                            'mission_abort=FALSE'
                        )
                    continue
                self._abort_operator_front_resume(
                    f'robot={robot_id}; front_action_status={ticket.status}; '
                    f'error={ticket.error or "none"}'
                )
                return True

        if index >= len(required_order):
            with self.lock:
                self.atomic_resume_dispatched = True
            self._finish_atomic_resume_transaction(
                cohort,
                'all preserved front actions resumed through the router operator '
                'lifecycle and passed per-robot stability confirmation',
            )
            return True

        if not current_robot:
            robot_id = required_order[index]
            ticket = tickets[robot_id]

            with self.lock:
                view = self.robots.get(robot_id)
                navigation_token = (
                    self._navigation_state_token(view.navigation_state)
                    if view is not None
                    else 'FLEET_STATE_MISSING'
                )

            if ticket.result_event.is_set():
                if ticket.status != GoalStatus.STATUS_SUCCEEDED:
                    self._abort_operator_front_resume(
                        f'robot={robot_id}; terminal_before_resume; '
                        f'status={ticket.status}; error={ticket.error or "none"}'
                    )
                    return True
                with self.lock:
                    self.atomic_resume_dispatch_index += 1
                    self.fleet_operator_paused_robots.discard(robot_id)
                return True

            ready, ready_reason = self._resume_robot_is_ready(robot_id)
            if navigation_token != 'PAUSED':
                ready = False
                ready_reason = f'navigation_state={navigation_token}; expected=PAUSED'

            if not ready:
                elapsed = now - (
                    self.atomic_resume_gate_prepare_started_wall or now
                )
                if elapsed >= self.fleet_normal_resume_start_timeout_sec:
                    self._abort_operator_front_resume(
                        f'robot={robot_id}; pre_resume_timeout; {ready_reason}'
                    )
                    return True
                if (
                    now - self.atomic_resume_pending_last_log_wall
                    >= self.atomic_resume_pending_log_period_sec
                ):
                    with self.lock:
                        self.atomic_resume_pending_last_log_wall = now
                        self.phase = 'FLEET_RESUME_WAITING_PAUSED_FRONT_ACTION'
                        self.detail = (
                            f'Waiting to operator-resume {robot_id}: {ready_reason}'
                        )
                    self.get_logger().warning(
                        'F2 PRESERVED FRONT NEXT ROBOT WAIT | '
                        f'robot={robot_id} | reason={ready_reason}'
                    )
                return True

            self._publish_robot_command(self.resume_pub, robot_id)
            with self.lock:
                self.atomic_resume_current_robot = robot_id
                self.atomic_resume_current_dispatch_wall = now
                self.atomic_resume_current_stable_since_wall = None
                self.atomic_resume_current_recovery_hold_started_wall = None
                self.atomic_resume_current_recovery_hold_reason = ''
                self.atomic_resume_dispatched_robots.add(robot_id)
                self.atomic_resume_pending_last_log_wall = 0.0
                self.phase = 'FLEET_RESUME_PRESERVED_FRONT_ACTIONS'
                self.detail = (
                    f'{robot_id} operator resume requested for the same front '
                    'action; waiting for RESUME_WAIT -> RESUMING -> NAVIGATING'
                )
            self.get_logger().warning(
                'F2 PRESERVED FRONT RESUME REQUEST DISPATCHED | '
                f'robot={robot_id} | order={index + 1}/{len(required_order)} | '
                'same_front_action=TRUE | fresh_front_goal=FALSE | '
                'custom_fleet_ramp=DISABLED'
            )
            return True

        ticket = tickets[current_robot]
        with self.lock:
            view = self.robots.get(current_robot)
            navigation_token = (
                self._navigation_state_token(view.navigation_state)
                if view is not None
                else 'FLEET_STATE_MISSING'
            )
            physical_ready = bool(self.physical_ready.get(current_robot, False))
            physical_state = self.physical_state.get(current_robot, 'UNKNOWN')

        if ticket.result_event.is_set():
            if ticket.status != GoalStatus.STATUS_SUCCEEDED:
                superseded, supersession_detail = (
                    self._resume_ticket_superseded_by_finalization(
                        current_robot, ticket
                    )
                )
                if superseded:
                    self._advance_resume_after_finalization_supersession(
                        current_robot,
                        ticket,
                        now,
                        supersession_detail,
                    )
                    return True
                self._abort_operator_front_resume(
                    f'robot={current_robot}; action_finished_during_resume; '
                    f'status={ticket.status}; error={ticket.error or "none"}'
                )
                return True
            with self.lock:
                self.fleet_operator_paused_robots.discard(current_robot)
                self.fleet_operator_resumed_robots.add(current_robot)
                self.atomic_resume_dispatch_index += 1
                self.atomic_resume_current_robot = ''
                self.atomic_resume_current_dispatch_wall = None
                self.atomic_resume_current_stable_since_wall = None
                self.atomic_resume_current_recovery_hold_started_wall = None
                self.atomic_resume_current_recovery_hold_reason = ''
                self.atomic_resume_gate_prepare_started_wall = now
            self.get_logger().warning(
                'F2 PRESERVED FRONT ACTION REACHED DURING RESUME | '
                f'robot={current_robot} | advancing_to_next_robot'
            )
            return True

        recovery_hold_reason = self._operator_resume_recovery_hold_reason(
            current_robot
        )
        if recovery_hold_reason:
            with self.lock:
                recovery_hold_started = (
                    self.atomic_resume_current_recovery_hold_started_wall
                )
                previous_hold_reason = self.atomic_resume_current_recovery_hold_reason
                if recovery_hold_started is None:
                    recovery_hold_started = now
                    self.atomic_resume_current_recovery_hold_started_wall = now
                    self.atomic_resume_current_recovery_hold_reason = recovery_hold_reason
                else:
                    self.atomic_resume_current_recovery_hold_reason = recovery_hold_reason
                # Freeze the normal resume confirmation clock. Recovery has its
                # own bounded allowance inherited from physical continuity.
                self.atomic_resume_current_dispatch_wall = now
                self.atomic_resume_current_stable_since_wall = None
            recovery_elapsed = now - recovery_hold_started
            if previous_hold_reason != recovery_hold_reason or recovery_elapsed <= 0.05:
                self.get_logger().warning(
                    'F2 PRESERVED FRONT RECOVERY CONTINUATION HOLD | '
                    f'robot={current_robot} | reason={recovery_hold_reason} | '
                    f'max_hold={self.physical_recovery_continuation_timeout_sec:.1f}s | '
                    'same_front_action=TRUE | mission_abort=FALSE'
                )
            if recovery_elapsed >= self.physical_recovery_continuation_timeout_sec:
                self._abort_operator_front_resume(
                    f'robot={current_robot}; recovery_continuation_timeout; '
                    f'held={recovery_elapsed:.1f}s; last_reason={recovery_hold_reason}'
                )
                return True
            if (
                now - self.atomic_resume_pending_last_log_wall
                >= self.atomic_resume_pending_log_period_sec
            ):
                with self.lock:
                    self.atomic_resume_pending_last_log_wall = now
                    self.phase = 'FLEET_RESUME_RECOVERY_CONTINUATION_HOLD'
                    self.detail = (
                        f'Waiting for {current_robot}: {recovery_hold_reason}; '
                        'same preserved front action remains authoritative'
                    )
                self.get_logger().warning(
                    'F2 PRESERVED FRONT RECOVERY CONTINUATION WAIT | '
                    f'robot={current_robot} | held={recovery_elapsed:.2f}/'
                    f'{self.physical_recovery_continuation_timeout_sec:.2f}s | '
                    f'reason={recovery_hold_reason}'
                )
            return True

        with self.lock:
            recovery_hold_started = self.atomic_resume_current_recovery_hold_started_wall
            recovery_hold_previous_reason = self.atomic_resume_current_recovery_hold_reason
        if recovery_hold_started is not None:
            held_duration = max(0.0, now - recovery_hold_started)
            with self.lock:
                self.atomic_resume_current_recovery_hold_started_wall = None
                self.atomic_resume_current_recovery_hold_reason = ''
                self.atomic_resume_current_dispatch_wall = now
                self.atomic_resume_current_stable_since_wall = None
                self.atomic_resume_pending_last_log_wall = 0.0
            current_dispatch_wall = now
            current_stable_since = None
            self.get_logger().warning(
                'F2 PRESERVED FRONT RECOVERY CONTINUATION RESUMED | '
                f'robot={current_robot} | held={held_duration:.2f}s | '
                f'previous_reason={recovery_hold_previous_reason} | '
                'NAVIGATING+STABLE confirmation restarts now.'
            )

        abort_reason = self._operator_resume_abort_reason(current_robot)
        if abort_reason:
            self._abort_operator_front_resume(
                f'robot={current_robot}; {abort_reason}'
            )
            return True

        if navigation_token in {'RESUME_REJECTED', 'CANCELED', 'ERROR', 'ABORTED'}:
            self._abort_operator_front_resume(
                f'robot={current_robot}; navigation_state={navigation_token}'
            )
            return True

        if (
            navigation_token == 'NAVIGATING'
            and physical_ready
            and physical_state == 'STABLE'
        ):
            # STAGE2H_P1_EARLY_FOLLOWER_REARM
            #
            # Do not make the selected leader drive alone for the complete
            # 2.5 s safety-confirmation window.  Once its resumed backend is
            # genuinely NAVIGATING and physical stability is proven, allow
            # both logical V7.1 followers to return to FORMATION together.
            #
            # The atomic transaction remains active below and still requires
            # fleet_normal_resume_stable_sec before it is declared complete.
            rearm_followers = False
            with self.lock:
                if (
                    current_robot == self.leader_robot
                    and not self.atomic_resume_followers_released
                ):
                    self.atomic_resume_followers_released = True
                    rearm_followers = True

            if rearm_followers:
                self.get_logger().warning(
                    'F2 V7.1 FOLLOWERS EARLY REARMED AFTER LEADER RESUME | '
                    f'leader={current_robot} | '
                    f'followers={self.ordered_robots[1:]} | '
                    f'safety_confirmation='
                    f'{self.fleet_normal_resume_stable_sec:.2f}s | '
                    'followers_resume_together=TRUE'
                )

            if current_stable_since is None:
                current_stable_since = now
                with self.lock:
                    self.atomic_resume_current_stable_since_wall = now
            stable_elapsed = now - current_stable_since
            if stable_elapsed >= self.fleet_normal_resume_stable_sec:
                with self.lock:
                    self.fleet_operator_paused_robots.discard(current_robot)
                    self.fleet_operator_resumed_robots.add(current_robot)
                    self.atomic_resume_dispatch_index += 1
                    self.atomic_resume_current_robot = ''
                    self.atomic_resume_current_dispatch_wall = None
                    self.atomic_resume_current_stable_since_wall = None
                    self.atomic_resume_current_recovery_hold_started_wall = None
                    self.atomic_resume_current_recovery_hold_reason = ''
                    self.atomic_resume_gate_prepare_started_wall = now
                    next_index = self.atomic_resume_dispatch_index
                self.get_logger().warning(
                    'F2 PRESERVED FRONT ROBOT CONFIRMED | '
                    f'robot={current_robot} | navigating_stable='
                    f'{stable_elapsed:.2f}s | next_index={next_index}'
                )
                return True
        else:
            with self.lock:
                self.atomic_resume_current_stable_since_wall = None

        elapsed = now - (current_dispatch_wall or now)
        if elapsed >= self.fleet_normal_resume_start_timeout_sec:
            self._abort_operator_front_resume(
                f'robot={current_robot}; confirmation_timeout; '
                f'navigation={navigation_token}; physical={physical_state}; '
                f'physical_ready={physical_ready}'
            )
            return True

        if (
            now - self.atomic_resume_pending_last_log_wall
            >= self.atomic_resume_pending_log_period_sec
        ):
            stable_elapsed = (
                now - current_stable_since
                if current_stable_since is not None
                else 0.0
            )
            with self.lock:
                self.atomic_resume_pending_last_log_wall = now
                self.phase = 'FLEET_RESUME_PRESERVED_FRONT_ACTIONS'
                self.detail = (
                    f'Waiting for {current_robot}: navigation={navigation_token}, '
                    f'physical={physical_state}, stable={stable_elapsed:.2f}/'
                    f'{self.fleet_normal_resume_stable_sec:.2f}s'
                )
            self.get_logger().warning(
                'F2 PRESERVED FRONT ROBOT CONFIRMATION WAIT | '
                f'robot={current_robot} | elapsed={elapsed:.2f}s | '
                f'navigation={navigation_token} | physical={physical_state} | '
                f'stable={stable_elapsed:.2f}/'
                f'{self.fleet_normal_resume_stable_sec:.2f}s'
            )
        return True

    def _synchronize_holds(self) -> None:
        with self.lock:
            fleet_paused = self.fleet_paused or self.fleet_mode == 'PAUSED'
            retry_hold_active = self.retry_hold_active
            retry_hold_reason = self.retry_hold_reason
            retry_hold_robot = self.retry_hold_robot or self.leader_robot
            finalization_hold_active = self.finalization_hold_active
            finalization_active_robot = self.finalization_active_robot
            finalization_hold_reason = self.finalization_hold_reason
            finalization_continuation_robots = set(
                self.finalization_continuation_robots
            )
            predictive_hold_robots = set(
                self.predictive_acquisition_hold_robots_v6_12_2
            )
            predictive_hold_reason = self.predictive_acquisition_hold_reason_v6_12_2
            continuous_hold_robots_v7_1 = set(self.continuous_formation_hold_robots_v7_1)
            continuous_hold_reason_v7_1 = self.continuous_formation_hold_reason_v7_1
            active = self.active
            current_tickets = dict(self.current_tickets)
            route_paused_tickets = dict(self.route_style_paused_tickets)
        unsafe = self._unsafe_robots()
        now = time.monotonic()

        # ================================================================
        # USER FLEET PAUSE: atomic operator pause of preserved front actions.
        # Every active-front member not already held by an F2 retry/finalization/
        # safety stage receives /pause_request in the same coordinator cycle.
        # Passive F2 holds remain stopped but are not operator-resume members.
        # The router cancels only each Nav2 backend and keeps the front action alive.
        # ================================================================
        if active and fleet_paused:
            with self.lock:
                if not self.fleet_front_pause_active:
                    self.fleet_front_pause_active = True
                    self.fleet_front_pause_cycle += 1
                    self.atomic_phase_lock_active = True
                    self.atomic_pause_dispatched = False
                    self.atomic_pause_complete = False
                    self.atomic_resume_active = False
                    self.atomic_resume_dispatched = False
                    self.atomic_resume_ready_since_wall = None
                    self.atomic_resume_synthetic_reached.clear()
                    self.atomic_resume_tickets.clear()
                    self.atomic_resume_targets.clear()
                    self.atomic_resume_required_order = []
                    self.atomic_resume_dispatch_index = 0
                    self.atomic_resume_current_robot = ''
                    self.atomic_resume_current_dispatch_wall = None
                    self.atomic_resume_current_stable_since_wall = None
                    self.atomic_resume_current_recovery_hold_started_wall = None
                    self.atomic_resume_current_recovery_hold_reason = ''
                    self.atomic_resume_dispatched_robots.clear()
                    self.atomic_resume_followers_released = False
                    self.fleet_operator_pause_tickets.clear()
                    self.fleet_operator_passive_holds.clear()
                    self.fleet_operator_pause_requested.clear()
                    self.fleet_operator_paused_robots.clear()
                    self.fleet_operator_pause_failures.clear()
                    self.fleet_operator_resumed_robots.clear()
                    self.follower_update_guard_until.clear()

                    candidates = {
                        robot_id: ticket
                        for robot_id, ticket in current_tickets.items()
                        if not ticket.result_event.is_set()
                    }
                    # V6.1 surgical correction: paused_by_f2 is the authoritative
                    # set of robots already stopped by retry/finalization/safety
                    # formation logic. Such passive holds must remain stopped but
                    # must not join or block the user operator resume transaction.
                    passive_holds = set(candidates).intersection(
                        self.paused_by_f2
                    )
                    active_candidates = {
                        robot_id: ticket
                        for robot_id, ticket in candidates.items()
                        if robot_id not in passive_holds
                    }
                    self.fleet_operator_passive_holds = set(passive_holds)
                    self.atomic_pause_cohort = self._ordered_resume_candidates(
                        set(active_candidates)
                    )
                    self.fleet_operator_pause_cohort = list(
                        self.atomic_pause_cohort
                    )
                    self.fleet_operator_pause_tickets = dict(active_candidates)
                    poses, targets = self._atomic_snapshot_targets(
                        active_candidates
                    )
                    self.atomic_pause_poses = poses
                    self.atomic_pause_targets = targets
                    self.fleet_operator_pause_started_wall = now
                    self.phase = 'FLEET_PAUSING_PRESERVED_FRONT_ACTIONS'
                    self.detail = (
                        'Atomic operator pause dispatched; complete router front '
                        'actions remain alive while their Nav2 backends stop'
                    )

                    cohort_to_pause = list(self.atomic_pause_cohort)
                    passive_holds_to_log = sorted(
                        self.fleet_operator_passive_holds
                    )

                else:
                    cohort_to_pause = []
                    passive_holds_to_log = []

            if cohort_to_pause:
                for robot_id in cohort_to_pause:
                    self._publish_robot_command(self.pause_pub, robot_id)
                with self.lock:
                    self.fleet_operator_pause_requested.update(cohort_to_pause)
                    self.atomic_pause_dispatched = True
                self.get_logger().warning(
                    'F2 ATOMIC PRESERVED FRONT PAUSE DISPATCHED | '
                    f'cycle={self.fleet_front_pause_cycle} | '
                    f'active_cohort={cohort_to_pause} | '
                    f'passive_holds_excluded={passive_holds_to_log} | '
                    'same_front_actions=TRUE'
                )

            with self.lock:
                cohort = list(self.fleet_operator_pause_cohort)
                pause_tickets = dict(self.fleet_operator_pause_tickets)
                pause_started = self.fleet_operator_pause_started_wall or now

            waiting: Dict[str, str] = {}
            failures: Dict[str, str] = {}
            paused_now: Set[str] = set()

            for robot_id in cohort:
                with self.lock:
                    ticket = pause_tickets.get(robot_id)
                    live_ticket = self.current_tickets.get(robot_id)
                    view = self.robots.get(robot_id)
                    token = (
                        self._navigation_state_token(view.navigation_state)
                        if view is not None
                        else 'FLEET_STATE_MISSING'
                    )

                if ticket is None:
                    failures[robot_id] = 'front_action_ticket_missing'
                    continue

                if (
                    not ticket.result_event.is_set()
                    and live_ticket is not ticket
                ):
                    failures[robot_id] = 'front_action_identity_changed'
                    continue

                if ticket.result_event.is_set():
                    if ticket.status == GoalStatus.STATUS_SUCCEEDED:
                        continue
                    failures[robot_id] = (
                        f'front_action_terminal_status={ticket.status}'
                    )
                    continue

                if token == 'PAUSED':
                    paused_now.add(robot_id)
                elif token in {
                    'PAUSING',
                    'CANCELING',
                    'RESUME_WAIT',
                    'NAVIGATING',
                    'SENDING',
                    'PLANNING',
                    'REPLANNING',
                }:
                    waiting[robot_id] = token
                elif token in {'PAUSE_REJECTED', 'ERROR', 'ABORTED'}:
                    failures[robot_id] = token
                else:
                    waiting[robot_id] = token

            with self.lock:
                self.fleet_operator_paused_robots = set(paused_now)
                self.fleet_operator_pause_failures = dict(failures)
                self.hold_reason = 'USER_FLEET_OPERATOR_PAUSE'
                self.hold_clear_since_wall = None

            if failures:
                self._fail_mission(
                    'preserved_front_operator_pause_failed: '
                    f'{failures}'
                )
                return

            if not waiting:
                with self.lock:
                    self.atomic_pause_complete = True
                    self.coordinated_pause_complete = True
                    self.phase = 'PAUSED'
                    self.detail = (
                        'Atomic Fleet pause complete; every live complete front '
                        'action is preserved inside the router and reports PAUSED'
                    )
                return

            if (now - pause_started) >= self.fleet_operator_pause_timeout_sec:
                self._fail_mission(
                    'preserved_front_operator_pause_timeout: '
                    f'waiting={waiting}; timeout='
                    f'{self.fleet_operator_pause_timeout_sec:.1f}s'
                )
                return

            with self.lock:
                self.phase = 'FLEET_PAUSING_PRESERVED_FRONT_ACTIONS'
                self.detail = (
                    f'Waiting for preserved front actions to report PAUSED: '
                    f'{waiting}'
                )
            return

        # Build the set of mission robots that still own either a live front
        # action or a route-style paused ticket waiting to be reissued.
        with self.lock:
            tracked_robots = set(self.active_goal_robots)
            tracked_robots.update(
                robot_id
                for robot_id, ticket in self.current_tickets.items()
                if not ticket.result_event.is_set() or ticket.fleet_pause_requested
            )
            tracked_robots.update(self.fleet_operator_pause_cohort)
            tracked_robots.update(self.route_style_paused_tickets)

        if unsafe:
            desired_nonfleet_paused = tracked_robots - unsafe
            reason = 'FORMATION_SAFETY_HOLD unsafe=' + ','.join(sorted(unsafe))
        elif retry_hold_active:
            desired_nonfleet_paused = tracked_robots - {retry_hold_robot}
            reason = retry_hold_reason or 'NAV2_RETRY_PEER_HOLD'
        elif active and continuous_hold_robots_v7_1:
            desired_nonfleet_paused = tracked_robots.intersection(continuous_hold_robots_v7_1)
            reason = continuous_hold_reason_v7_1 or 'V7_1_CONTINUOUS_FORMATION_TRUE_HOLD'
        elif active and predictive_hold_robots:
            desired_nonfleet_paused = tracked_robots.intersection(predictive_hold_robots)
            reason = (
                predictive_hold_reason
                or 'PREDICTIVE_ACQUISITION_TRUE_HOLD'
            )
        elif finalization_hold_active:
            allowed_finalization_movers = {finalization_active_robot}
            allowed_finalization_movers.update(finalization_continuation_robots)
            desired_nonfleet_paused = (
                tracked_robots - allowed_finalization_movers
            )
            reason = (
                finalization_hold_reason
                or 'SEQUENTIAL_FOLLOWER_FINALIZATION_HOLD'
            )
        else:
            desired_nonfleet_paused = set()
            reason = ''

        # ================================================================
        # USER FLEET RESUME: sequential router operator resume of the same
        # complete front actions. No action recreation, Fleet gate token or
        # custom Fleet velocity ramp is used.
        # ================================================================
        with self.lock:
            route_paused = dict(self.route_style_paused_tickets)
            front_pause_active = self.fleet_front_pause_active
            pause_complete = self.atomic_pause_complete
            operator_paused = set(self.fleet_operator_paused_robots)

        if active and (
            front_pause_active
            or operator_paused
            or self.atomic_resume_active
        ):
            if self._handle_atomic_fleet_resume(
                route_paused=route_paused,
                front_pause_active=front_pause_active,
                pause_complete=pause_complete,
                desired_nonfleet_paused=desired_nonfleet_paused,
                now=now,
            ):
                return

        # Non-fleet holds continue using the same router pause/resume topics,
        # but remain separate from the user Fleet operator-pause cohort.
        with self.lock:
            live_front_robots = set(self.active_goal_robots)
            live_front_robots.update(
                robot_id
                for robot_id, ticket in self.current_tickets.items()
                if (
                    not ticket.result_event.is_set()
                    and not ticket.fleet_pause_requested
                )
            )
            desired_router_paused = desired_nonfleet_paused & live_front_robots
            currently_paused = set(self.paused_by_f2)
            route_paused_now = set(self.route_style_paused_tickets)

        for robot_id in sorted(desired_router_paused - currently_paused):
            self._publish_robot_command(self.pause_pub, robot_id)
            with self.lock:
                self.paused_by_f2.add(robot_id)

        to_clear = currently_paused - desired_router_paused
        if to_clear:
            with self.lock:
                if self.hold_clear_since_wall is None:
                    self.hold_clear_since_wall = now
                hold_clear_since = self.hold_clear_since_wall
            if (
                hold_clear_since is not None
                and (now - hold_clear_since) >= self.hold_resume_confirmation_sec
            ):
                resumed_backend: List[str] = []
                for robot_id in sorted(to_clear):
                    if robot_id not in route_paused_now:
                        self._publish_robot_command(self.resume_pub, robot_id)
                        resumed_backend.append(robot_id)
                    with self.lock:
                        self.paused_by_f2.discard(robot_id)
                with self.lock:
                    self.hold_clear_since_wall = None
                if resumed_backend:
                    self.get_logger().warning(
                        'F2 INTERNAL HOLD DELTA RESUME | '
                        f'robots={resumed_backend}'
                    )
        elif desired_router_paused:
            with self.lock:
                self.hold_clear_since_wall = None

        with self.lock:
            if desired_nonfleet_paused:
                self.hold_reason = reason
                if (
                    not self.phase.startswith('FINALIZING')
                    and self.phase not in {
                        'STAGING', 'LEADER_RETRY_HOLD', 'FOLLOWER_RETRY_HOLD'
                    }
                ):
                    if unsafe:
                        self.phase = 'SAFETY_HOLD'
                    elif retry_hold_active:
                        self.phase = (
                            'FOLLOWER_RETRY_HOLD'
                            if retry_hold_robot != self.leader_robot
                            else 'LEADER_RETRY_HOLD'
                        )
                    elif finalization_hold_active:
                        self.phase = 'FINALIZING_HOLD'
                    elif continuous_hold_robots_v7_1:
                        self.phase = 'CONTINUOUS_FORMATION_TRUE_HOLD'
                    elif predictive_hold_robots:
                        self.phase = 'PREDICTIVE_ACQUISITION_TRUE_HOLD'
                self.detail = reason
            elif not self.route_style_paused_tickets and not self.atomic_resume_active:
                self.hold_reason = ''

    def _movement_is_held(self) -> bool:
        now = time.monotonic()
        with self.lock:
            expired = [
                robot_id
                for robot_id, deadline in self.follower_update_guard_until.items()
                if deadline <= now
            ]
            for robot_id in expired:
                self.follower_update_guard_until.pop(robot_id, None)
            return (
                bool(self.paused_by_f2)
                or bool(self.fleet_operator_paused_robots)
                or bool(self.route_style_paused_tickets)
                or bool(self.route_style_pause_failures)
                or self.fleet_paused
                or self.atomic_phase_lock_active
                or self.atomic_resume_active
                or bool(self.follower_update_guard_until)
            )

    def _publish_robot_command(
        self,
        publisher,
        robot_id: str,
    ) -> None:
        publisher.publish(String(data=robot_id))

    def _cancel_all_router_goals(self) -> None:
        with self.lock:
            robots = (
                set(self.active_goal_robots)
                | set(self.current_tickets)
                | set(self.route_style_paused_tickets)
                | set(self.ordered_robots)
            )
        for robot_id in sorted(robots):
            if robot_id:
                self._publish_robot_command(self.cancel_pub, robot_id)

    def _drain_terminal_router_ownership(self) -> Tuple[bool, str]:
        """Cancel leftover completed-Fleet front actions before success.

        A robot may be PAUSED by F2 or safety recovery after it has already reached
        its physical final slot. Resuming that stale goal would move a completed
        robot; clearing coordinator bookkeeping without touching the router leaves
        ownership behind and rejects the next Fleet mission. V6.6 therefore cancels
        only non-terminal front actions and waits for a reusable terminal router state.
        """
        terminal_states = {
            'IDLE', 'SUCCEEDED', 'REACHED', 'CANCELED', 'ABORTED'
        }
        with self.lock:
            order = list(self.ordered_robots)
        if not order:
            return True, 'no Fleet robots require terminal drain'

        def snapshot() -> Dict[str, str]:
            with self.lock:
                return {
                    robot_id: self._navigation_state_token(
                        self.robots[robot_id].navigation_state
                    )
                    for robot_id in order
                    if robot_id in self.robots
                }

        states = snapshot()
        pending = [
            robot_id for robot_id in order
            if states.get(robot_id, 'UNKNOWN') not in terminal_states
        ]
        if not pending:
            self.get_logger().info(
                'F2 TERMINAL ROUTER DRAIN COMPLETE | '
                f'states={states} | no stale front ownership remained.'
            )
            return True, 'all Fleet router states already terminal'

        # A just-succeeded Nav2 action can reach the coordinator callback before
        # the router status topic changes NAVIGATING -> REACHED. Give that status
        # propagation a short grace period so terminal drain does not cancel a
        # final action that already completed successfully.
        grace_deadline = time.monotonic() + self.terminal_router_success_grace_sec_v6_10
        if self.terminal_router_success_grace_sec_v6_10 > 0.0:
            self.get_logger().warning(
                'F2 V6.10 TERMINAL ROUTER SUCCESS GRACE | '
                f'pending={pending} | grace={self.terminal_router_success_grace_sec_v6_10:.2f}s | '
                'waiting for just-succeeded router status propagation before cancel'
            )
        while pending and time.monotonic() < grace_deadline:
            if self.cancel_event.is_set():
                return False, 'fleet cancel received during terminal router success grace'
            time.sleep(self.terminal_router_drain_poll_sec)
            states = snapshot()
            pending = [
                robot_id for robot_id in order
                if states.get(robot_id, 'UNKNOWN') not in terminal_states
            ]
        if not pending:
            self.get_logger().info(
                'F2 V6.10 TERMINAL ROUTER NATURAL TERMINAL | '
                f'states={states} | no drain cancel required after success grace.'
            )
            return True, 'router naturally reached terminal state after success grace'

        self._set_phase(
            'FINALIZING_TERMINAL_DRAIN',
            (
                'All physical column slots are complete; canceling leftover '
                f'non-terminal Fleet front actions before success: {pending}'
            ),
        )
        self.get_logger().warning(
            'F2 TERMINAL ROUTER DRAIN START | '
            f'pending={pending} | states={states}'
        )
        for robot_id in pending:
            self._publish_robot_command(self.cancel_pub, robot_id)
        self.get_logger().warning(
            'F2 TERMINAL ROUTER DRAIN CANCEL | '
            f'robots={pending} | completed goals will NOT be resumed.'
        )

        deadline = time.monotonic() + self.terminal_router_drain_timeout_sec
        last_pending: Optional[Tuple[str, ...]] = None
        while time.monotonic() < deadline:
            if self.cancel_event.is_set():
                return False, 'fleet cancel received during terminal router drain'
            states = snapshot()
            pending = [
                robot_id for robot_id in order
                if states.get(robot_id, 'UNKNOWN') not in terminal_states
            ]
            if not pending:
                self.get_logger().info(
                    'F2 TERMINAL ROUTER DRAIN COMPLETE | '
                    f'states={states} | next Fleet mission is reusable.'
                )
                return True, 'all Fleet router states are terminal/reusable'
            pending_key = tuple(pending)
            if pending_key != last_pending:
                self.get_logger().warning(
                    'F2 TERMINAL ROUTER DRAIN WAIT | '
                    f'pending={pending} | states={states}'
                )
                last_pending = pending_key
            time.sleep(self.terminal_router_drain_poll_sec)

        states = snapshot()
        pending = [
            robot_id for robot_id in order
            if states.get(robot_id, 'UNKNOWN') not in terminal_states
        ]
        return (
            False,
            'terminal router drain timed out after '
            f'{self.terminal_router_drain_timeout_sec:.1f}s; '
            f'pending={pending}; states={states}',
        )

    def _release_fleet_ownership(self) -> None:
        if not self.fleet_cancel_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warning(
                'Fleet cancel service unavailable; ownership may remain FORMATION'
            )
            return
        self.fleet_cancel_client.call_async(Trigger.Request())

    def _cancel_mission(self, reason: str) -> None:
        with self.lock:
            if self.mission_terminalized:
                self.get_logger().warning(
                    'F2 TERMINAL CANCEL IGNORED | '
                    f'mission={self.mission_id} | existing_phase={self.phase} | '
                    f'reason={reason}'
                )
                return
            self.mission_terminalized = True
        self._continuous_formation_release_followers_to_nav2_v7_1()
        self._cancel_all_router_goals()
        self._reset_coupled_speed_limits()
        with self.lock:
            self.coupled_mode_active = False
            self.phase = 'CANCELED'
            self.detail = reason
            self.last_error = ''
            self.active = False
            self.completed_wall = time.monotonic()
            self.active_goal_robots.clear()
            self.current_tickets.clear()
            self.route_style_paused_tickets.clear()
            self.route_style_pause_failures.clear()
            self.fleet_front_pause_active = False
            self.fleet_front_resume_clear_since_wall = None
            self._reset_coordinated_pause_resume_state_locked()
            self.paused_by_f2.clear()
            self.predictive_acquisition_hold_robots_v6_12_2.clear()
            self.predictive_acquisition_hold_reason_v6_12_2 = ''
            self.retry_hold_active = False
            self.retry_hold_reason = ''
            self.retry_hold_robot = ''
            self.finalization_hold_active = False
            self.finalization_active_robot = ''
            self.finalization_hold_reason = ''
            self.finalization_stage = ''
            self.finalization_continuation_robots.clear()
            self.finalization_handoff_heading = None
            self.finalization_handoff_release_distance = 0.0
            self.finalization_handoff_ready = False
        self._release_fleet_ownership()
        self._publish_status()

    def _fail_mission(self, reason: str) -> None:
        with self.lock:
            if self.mission_terminalized:
                self.get_logger().warning(
                    'F2 DUPLICATE TERMINAL FAILURE IGNORED | '
                    f'mission={self.mission_id} | existing_phase={self.phase} | '
                    f'reason={reason}'
                )
                return
            self.mission_terminalized = True
        self._continuous_formation_release_followers_to_nav2_v7_1()
        self._cancel_all_router_goals()
        self._reset_coupled_speed_limits()
        with self.lock:
            self.coupled_mode_active = False
            self.phase = 'FAILED'
            self.detail = reason
            self.last_error = reason
            self.active = False
            self.completed_wall = time.monotonic()
            self.active_goal_robots.clear()
            self.current_tickets.clear()
            self.route_style_paused_tickets.clear()
            self.route_style_pause_failures.clear()
            self.fleet_front_pause_active = False
            self.fleet_front_resume_clear_since_wall = None
            self._reset_coordinated_pause_resume_state_locked()
            self.paused_by_f2.clear()
            self.predictive_acquisition_hold_robots_v6_12_2.clear()
            self.predictive_acquisition_hold_reason_v6_12_2 = ''
            self.retry_hold_active = False
            self.retry_hold_reason = ''
            self.retry_hold_robot = ''
            self.finalization_hold_active = False
            self.finalization_active_robot = ''
            self.finalization_hold_reason = ''
            self.finalization_stage = ''
            self.finalization_continuation_robots.clear()
            self.finalization_handoff_heading = None
            self.finalization_handoff_release_distance = 0.0
            self.finalization_handoff_ready = False
        self.get_logger().error(
            f'F2 COLUMN FAILED | mission={self.mission_id} | reason={reason}'
        )
        self._release_fleet_ownership()
        self._publish_status()

    def _set_phase(self, phase: str, detail: str) -> None:
        with self.lock:
            self.phase = phase
            self.detail = detail
        self.get_logger().info(
            f'F2 COLUMN STATE -> {phase} | mission={self.mission_id} | {detail}'
        )
        self._publish_status()

    @staticmethod
    def _pose_dict(pose: Pose) -> dict:
        return {
            'position': {
                'x': float(pose.position.x),
                'y': float(pose.position.y),
                'z': float(pose.position.z),
            },
            'orientation': {
                'x': float(pose.orientation.x),
                'y': float(pose.orientation.y),
                'z': float(pose.orientation.z),
                'w': float(pose.orientation.w),
            },
        }

    def _publish_targets(self) -> None:
        message = PoseArray()
        message.header.frame_id = self.global_frame
        message.header.stamp = self.get_clock().now().to_msg()
        with self.lock:
            for robot_id in self.ordered_robots:
                target = self.last_targets.get(robot_id)
                if target is not None:
                    message.poses.append(self._copy_pose(target.pose))
        self.targets_pub.publish(message)

    @staticmethod
    def _json_safe_v7_1(value):
        if isinstance(value, float):
            return value if math.isfinite(value) else None
        if isinstance(value, dict):
            return {str(key): ColumnFormationCoordinator._json_safe_v7_1(item) for key, item in value.items()}
        if isinstance(value, (list, tuple, set)):
            return [ColumnFormationCoordinator._json_safe_v7_1(item) for item in value]
        return value

    def _publish_status(self) -> None:
        with self.lock:
            payload = {
                'active': bool(self.active),
                'mission_id': self.mission_id,
                'phase': self.phase,
                'detail': self.detail,
                'leader_robot': self.leader_robot,
                'ordered_robots': list(self.ordered_robots),
                'spacing_m': float(self.spacing_m),
                'fleet_mode': self.fleet_mode,
                'fleet_formation': self.fleet_formation,
                'fleet_phase': self.fleet_phase,
                'fleet_paused': bool(self.fleet_paused),
                'all_agents_ready': bool(self.all_agents_ready),
                'ownership_confirmed': bool(self.ownership_confirmed),
                'active_goal_robots': sorted(self.active_goal_robots),
                'released_followers': sorted(self.released_followers),
                'coupled_column_enabled': bool(self.coupled_column_enabled),
                'coupled_mode_active': bool(self.coupled_mode_active),
                'coupled_acquisition_progress': float(
                    self.coupled_acquisition_progress
                ),
                'coupled_trajectory_length_m': float(
                    self.coupled_trajectory_length_m
                ),
                'coupled_speed_percent': dict(
                    self.coupled_last_speed_percent
                ),
                'paused_by_f2': sorted(self.paused_by_f2),
                'route_style_paused_front_actions': sorted(
                    self.route_style_paused_tickets
                ),
                'route_style_pause_failures': dict(
                    self.route_style_pause_failures
                ),
                'fleet_front_pause_active': bool(
                    self.fleet_front_pause_active
                ),
                'fleet_front_pause_cycle': int(
                    self.fleet_front_pause_cycle
                ),
                'front_action_resume_mode': 'ROUTER_OPERATOR_PRESERVED_FRONT_ACTION',
                'fleet_operator_pause_cohort': list(
                    self.fleet_operator_pause_cohort
                ),
                'fleet_operator_passive_holds': sorted(
                    self.fleet_operator_passive_holds
                ),
                'fleet_operator_pause_ticket_robots': sorted(
                    self.fleet_operator_pause_tickets
                ),
                'fleet_operator_pause_requested': sorted(
                    self.fleet_operator_pause_requested
                ),
                'fleet_operator_paused_robots': sorted(
                    self.fleet_operator_paused_robots
                ),
                'fleet_operator_pause_failures': dict(
                    self.fleet_operator_pause_failures
                ),
                'fleet_operator_resumed_robots': sorted(
                    self.fleet_operator_resumed_robots
                ),
                'atomic_pause_resume_enabled': bool(
                    self.atomic_pause_resume_enabled
                ),
                'atomic_phase_lock_active': bool(
                    self.atomic_phase_lock_active
                ),
                'atomic_pause_cohort': list(self.atomic_pause_cohort),
                'atomic_pause_dispatched': bool(self.atomic_pause_dispatched),
                'atomic_pause_complete': bool(self.atomic_pause_complete),
                'atomic_resume_active': bool(self.atomic_resume_active),
                'atomic_resume_dispatched': bool(
                    self.atomic_resume_dispatched
                ),
                'atomic_resume_cohort': list(self.atomic_resume_cohort),
                'atomic_resume_synthetic_reached': sorted(
                    self.atomic_resume_synthetic_reached
                ),
                'fleet_custom_resume_ramp_active': False,
                'operator_resume_required_order': list(
                    self.atomic_resume_required_order
                ),
                'operator_resume_dispatch_index': int(
                    self.atomic_resume_dispatch_index
                ),
                'operator_resume_current_robot': (
                    self.atomic_resume_current_robot
                ),
                'operator_resume_requested_robots': sorted(
                    self.atomic_resume_dispatched_robots
                ),
                'coordinated_pause_resume_enabled': bool(
                    self.coordinated_pause_resume_enabled
                ),
                'coordinated_pause_order': list(self.coordinated_pause_order),
                'coordinated_pause_index': int(self.coordinated_pause_index),
                'coordinated_pause_complete': bool(
                    self.coordinated_pause_complete
                ),
                'coordinated_resume_active': bool(
                    self.coordinated_resume_active
                ),
                'coordinated_resume_order': list(self.coordinated_resume_order),
                'coordinated_resume_index': int(self.coordinated_resume_index),
                'coordinated_resume_robot': self.coordinated_resume_robot,
                'physical_ready': dict(self.physical_ready),
                'physical_state': dict(self.physical_state),
                'follower_update_guard_until': dict(
                    self.follower_update_guard_until
                ),
                'hold_reason': self.hold_reason,
                'retry_hold_active': bool(self.retry_hold_active),
                'leader_retry_attempt': int(self.leader_retry_attempt),
                'leader_retry_limit': int(self.leader_abort_retry_count),
                'leader_pose_acceptance_used': bool(
                    self.leader_pose_acceptance_used
                ),
                'leader_position_error_m': self.leader_position_error_m,
                'leader_yaw_error_rad': self.leader_yaw_error_rad,
                'formation_anchor_pose': (
                    self._pose_dict(self.formation_anchor_pose)
                    if self.formation_anchor_pose is not None
                    else None
                ),
                'formation_anchor_position_shift_m': (
                    self.formation_anchor_position_shift_m
                ),
                'formation_anchor_yaw_shift_rad': (
                    self.formation_anchor_yaw_shift_rad
                ),
                'follower_retry_attempts': dict(self.follower_retry_attempts),
                'follower_retry_limit': int(
                    self.follower_finalization_retry_count
                ),
                'finalization_active_robot': self.finalization_active_robot,
                'finalization_stage': self.finalization_stage,
                'finalization_handoff_enabled': bool(
                    self.finalization_handoff_enabled
                ),
                'finalization_continuation_robots': sorted(
                    self.finalization_continuation_robots
                ),
                'finalization_handoff_ready': bool(
                    self.finalization_handoff_ready
                ),
                'pre_slot_targets': {
                    robot_id: self._pose_dict(target.pose)
                    for robot_id, target in self.pre_slot_targets.items()
                },
                'continuous_formation_v7_1_enabled': bool(self.continuous_formation_v7_1_enabled),
                'continuous_formation_shape_v7_1': self.continuous_formation_requested_shape_v7_1,
                'continuous_formation_owner_v7_1': dict(self.continuous_formation_last_owner_v7_1),
                'continuous_formation_errors_m_v7_1': dict(self.continuous_formation_follower_errors_v7_1),
                'continuous_formation_true_hold_v7_1': sorted(self.continuous_formation_hold_robots_v7_1),
                'last_error': self.last_error,
                'leader_goal': (
                    self._pose_dict(self.leader_goal.pose)
                    if self.leader_goal is not None
                    else None
                ),
                'targets': {
                    robot_id: self._pose_dict(target.pose)
                    for robot_id, target in self.last_targets.items()
                },
            }
        safe_payload = self._json_safe_v7_1(payload)
        self.status_pub.publish(String(data=json.dumps(safe_payload, sort_keys=True, allow_nan=False)))

    def destroy_node(self) -> bool:
        self.cancel_event.set()
        self._continuous_formation_release_followers_to_nav2_v7_1()
        self._cancel_all_router_goals()
        self._reset_coupled_speed_limits()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ColumnFormationCoordinator()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
