#!/usr/bin/env python3
"""OMOKAI F2 CANONICAL R1 TRAIL HYBRID V1 pace manager.

The executable/module name is intentionally retained so the already-installed
unified launch does not need another launch-file mutation. Predictive rendezvous,
fixed intercepts, capture, handoff and formation holds are NOT implemented here.

Authority split:
  * Geometry: follower ControllerServer plugin, one actual R1 travelled trail.
  * Pace: this node, longitudinal error only.
  * R1 actuation: existing entry_pace_proxy after Collision Monitor and before
    recovery_cmd_vel_gate.
  * R2 pace ceiling: existing entry_speed_scale input in FormationController.
  * R3: full catch-up reserve.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Dict

import rclpy
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64, String


MARKER = "OMOKAI_F2_CANONICAL_R1_TRAIL_HYBRID_V1_17_NATURAL_MOVING_TERMINAL_SYNC"


def clamp(value: float, low: float, high: float) -> float:
    return min(high, max(low, value))


def smoothstep(x: float) -> float:
    x = clamp(x, 0.0, 1.0)
    return x * x * (3.0 - 2.0 * x)


@dataclass
class FollowerStatus:
    error: float = math.inf
    e_long: float = 0.0
    e_lat: float = 0.0
    mode: str = "WAIT"
    wall: float = 0.0


class PredictiveFormationEntryManager(Node):
    """Compatibility-named continuous pace manager for the Hybrid V1 trial."""

    def __init__(self) -> None:
        super().__init__("predictive_formation_entry_manager")

        defaults = {
            "target_heartbeat_timeout_sec": 0.75,
            "status_timeout_sec": 0.70,
            "control_hz": 20.0,
            "startup_leader_scale": 1.00,
            "startup_release_error_m": 0.14,
            "startup_release_lateral_m": 0.08,
            "startup_release_positive_lag_m": 0.12,
            "startup_release_stable_sec": 0.80,
            "lag_soft_m": 0.07,
            "lag_medium_m": 0.18,
            "lag_hard_m": 0.40,
            "r2_lag_leader_min_scale": 0.45,
            "r3_lag_leader_min_scale": 0.45,
            "r3_lag_r2_min_scale": 0.70,
            "pace_down_per_sec": 0.45,
            "pace_up_per_sec": 0.20,
        }
        for key, value in defaults.items():
            self.declare_parameter(key, value)

        self.target_timeout = max(
            0.30, float(self.get_parameter("target_heartbeat_timeout_sec").value)
        )
        self.status_timeout = max(
            0.30, float(self.get_parameter("status_timeout_sec").value)
        )
        self.control_hz = max(5.0, float(self.get_parameter("control_hz").value))
        self.startup_scale = clamp(
            float(self.get_parameter("startup_leader_scale").value), 0.45, 1.00
        )
        self.startup_release_error = max(
            0.08, float(self.get_parameter("startup_release_error_m").value)
        )
        self.startup_release_lateral = max(
            0.04, float(self.get_parameter("startup_release_lateral_m").value)
        )
        self.startup_release_lag = max(
            0.04,
            float(self.get_parameter("startup_release_positive_lag_m").value),
        )
        self.startup_release_stable = max(
            0.25, float(self.get_parameter("startup_release_stable_sec").value)
        )
        self.lag_soft = max(0.02, float(self.get_parameter("lag_soft_m").value))
        self.lag_medium = max(
            self.lag_soft + 0.03, float(self.get_parameter("lag_medium_m").value)
        )
        self.lag_hard = max(
            self.lag_medium + 0.05, float(self.get_parameter("lag_hard_m").value)
        )
        self.r2_leader_min = clamp(
            float(self.get_parameter("r2_lag_leader_min_scale").value), 0.30, 0.80
        )
        self.r3_leader_min = clamp(
            float(self.get_parameter("r3_lag_leader_min_scale").value), 0.30, 0.80
        )
        self.r3_r2_min = clamp(
            float(self.get_parameter("r3_lag_r2_min_scale").value), 0.55, 0.90
        )
        self.pace_down = max(
            0.05, float(self.get_parameter("pace_down_per_sec").value)
        )
        self.pace_up = max(
            0.05, float(self.get_parameter("pace_up_per_sec").value)
        )

        # SELECTED-LEADER STAGE 2F-A
        #
        # Keep status/target state for every physical robot. The proven pace
        # mathematics below still uses the historical local names s2/s3,
        # but they are resolved at runtime to logical F1/F2 roles.
        self.robot_ids = ("robot_1", "robot_2", "robot_3")

        self.status: Dict[str, FollowerStatus] = {
            robot_id: FollowerStatus()
            for robot_id in self.robot_ids
        }

        self.target_wall: Dict[str, float] = {
            robot_id: 0.0
            for robot_id in self.robot_ids
        }

        # Safe compatibility default. The coordinator still has the explicit
        # Stage-2 safety lock that permits only robot_1 as physical leader.
        self.selected_leader = "robot_1"
        self.role_order = ("robot_1", "robot_2", "robot_3")

        self.f2_active = False
        self.startup_complete = False
        self.startup_good_since = 0.0
        self.current_leader_scale = 1.0
        self.current_r2_scale = 1.0
        self.last_tick = time.monotonic()
        self.last_log = 0.0

        # V1.13 terminal synchronization and obstacle-rejoin pacing are strictly
        # exceptional overlays. The V1.6 positive-longitudinal-lag algorithm
        # below remains byte-for-byte equivalent in its normal branch.
        self.obstacle_rejoin_active_v1_13 = False
        self.terminal_sync_active_v1_13 = False
        self.preterminal_slot_settle_active_v1_16 = False

        self.leader_pace_pub = self.create_publisher(
            Float64, "/omokai/fleet/formation/leader_entry_pace_scale", 10
        )
        # SELECTED-LEADER STAGE 2F-B2
        #
        # current_r2_scale remains the proven logical-F1 pace value.
        # Only its physical destination becomes role-aware.
        self.entry_speed_pubs = {
            robot_id: self.create_publisher(
                Float64,
                f"/omokai/fleet/formation/{robot_id}/entry_speed_scale",
                10,
            )
            for robot_id in self.robot_ids
        }
        self.leader_terminal_pub = self.create_publisher(
            Bool, "/omokai/fleet/formation/leader_terminal", 10
        )

        for rid in self.robot_ids:
            self.create_subscription(
                PoseStamped,
                f"/omokai/fleet/formation/{rid}/target",
                lambda msg, robot_id=rid: self._target_cb(robot_id, msg),
                10,
            )
            self.create_subscription(
                Vector3Stamped,
                f"/omokai/fleet/formation/{rid}/pairwise_status",
                lambda msg, robot_id=rid: self._status_cb(robot_id, msg),
                20,
            )

        # SELECTED-LEADER STAGE 2F-A
        #
        # This topic configures logical roles only. It is transient-local and
        # intentionally NOT used as the mission-active signal because the
        # coordinator retains the last selected leader after mission end.
        selected_leader_qos_stage2fa = QoSProfile(depth=1)
        selected_leader_qos_stage2fa.reliability = ReliabilityPolicy.RELIABLE
        selected_leader_qos_stage2fa.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self.create_subscription(
            String,
            "/omokai/fleet/formation/selected_leader",
            self._selected_leader_cb_stage2fa,
            selected_leader_qos_stage2fa,
        )

        self.create_subscription(
            Bool,
            "/omokai/fleet/formation/obstacle_rejoin_active_v1_13",
            self._obstacle_rejoin_cb_v1_13,
            10,
        )
        # V1.17 keeps this legacy subscription only so a stale/old publisher
        # cannot accidentally create a hold. The callback below explicitly
        # ignores TRUE; V1.17 never uses a pre-yaw R1 stop barrier.
        self.create_subscription(
            Bool,
            "/omokai/fleet/formation/preterminal_slot_settle_v1_16",
            self._preterminal_slot_settle_cb_v1_16,
            10,
        )

        self.create_timer(1.0 / self.control_hz, self._tick)

        self.get_logger().warning(
            "OMOKAI CANONICAL R1 TRAIL HYBRID PACE V1.6 NO ARTIFICIAL STARTUP CRAWL READY | "
            "predictive_intercept=NONE | capture=NONE | handoff=NONE | true_hold=NONE | "
            "pace_axis=POSITIVE_CANONICAL_TRAIL_LONGITUDINAL_LAG_ONLY | "
            f"startup_leader_scale={self.startup_scale:.2f} | "
            f"R2_lag->R1_min={self.r2_leader_min:.2f} | "
            f"R3_lag->R1_min={self.r3_leader_min:.2f},R2_min={self.r3_r2_min:.2f} | "
            "leader_actuator=EXISTING_PHYSICAL_ENTRY_PACE_PROXY | "
            "V1_14_centerline_merge=RETAINED | V1_15_startup_speed=V1_6_RESTORED | "
            "V1_17_preterminal_R1_hold=REMOVED | V1_17_natural_moving_terminal=TRUE | "
            "V1_16_exact_R1_mirror=RETAINED | "
            "V1_16_proactive_independent_MPPI_rejoin=RETAINED"
        )

    def _obstacle_rejoin_cb_v1_13(self, msg: Bool) -> None:
        active = bool(msg.data)
        if active != self.obstacle_rejoin_active_v1_13:
            self.get_logger().warning(
                "OMOKAI HYBRID V1.13 OBSTACLE REJOIN PACE | "
                f"active={active} | leader_target=0.35 | R2_target=0.55"
            )
        self.obstacle_rejoin_active_v1_13 = active

    def _preterminal_slot_settle_cb_v1_16(self, msg: Bool) -> None:
        # OMOKAI_F2_HYBRID_V1_17_NO_PREYAW_R1_HOLD
        # V1.16 used this signal to force R1 pace to 0.00. V1.17 explicitly
        # ignores it so Robot 1 remains its natural Nav2 motion even if an old
        # publisher accidentally sends TRUE.
        if bool(msg.data):
            self.get_logger().warning(
                "OMOKAI HYBRID V1.17 IGNORED OBSOLETE PRETERMINAL HOLD SIGNAL | "
                "R1_pace=NATURAL | action=NO_HOLD"
            )
        self.preterminal_slot_settle_active_v1_16 = False

    @staticmethod
    def _merge_alignment_scale_v1_14(lateral_error: float) -> float:
        """Startup-only mild convoy pacing while a follower is still off centerline."""
        lat = abs(float(lateral_error))
        if lat <= 0.08:
            return 1.0
        if lat >= 0.50:
            return 0.72
        x = (lat - 0.08) / (0.50 - 0.08)
        return 1.0 - 0.28 * smoothstep(x)

    @staticmethod
    def _turn_lock_scale_v1_17_4_s1d(lateral_error: float) -> float:
        """Post-merge turn containment without changing canonical trail geometry."""
        lat = abs(float(lateral_error))

        # Normal small trail noise: full convoy pace.
        if lat <= 0.04:
            return 1.0

        # If a follower starts opening laterally in a turn, progressively
        # create speed reserve for it. By 0.12 m, use the proven 0.72
        # convoy scale rather than allowing the turn to keep opening.
        if lat >= 0.12:
            return 0.72

        x = (lat - 0.04) / (0.12 - 0.04)
        return 1.0 - 0.28 * smoothstep(x)

    def _selected_leader_cb_stage2fa(self, msg: String) -> None:
        leader = str(msg.data).strip()

        role_orders = {
            "robot_1": ("robot_1", "robot_2", "robot_3"),
            "robot_2": ("robot_2", "robot_1", "robot_3"),
            "robot_3": ("robot_3", "robot_1", "robot_2"),
        }

        new_order = role_orders.get(leader)
        if new_order is None:
            self.get_logger().warning(
                "SELECTED-LEADER STAGE 2F-A INVALID LEADER IGNORED | "
                f"requested={leader!r} | active={self.selected_leader}"
            )
            return

        changed = new_order != self.role_order

        self.selected_leader = leader
        self.role_order = new_order

        if changed:
            # Do not allow retained/stale target heartbeats from the previous
            # role assignment to manufacture a false active mission.
            self.target_wall = {
                robot_id: 0.0
                for robot_id in self.robot_ids
            }

            self.status = {
                robot_id: FollowerStatus()
                for robot_id in self.robot_ids
            }

            self.f2_active = False
            self._reset_active_state()

        self.get_logger().warning(
            "SELECTED-LEADER STAGE 2F-A ROLE RESOLVED | "
            f"leader={self.role_order[0]} | "
            f"F1={self.role_order[1]} | "
            f"F2={self.role_order[2]} | "
            "PACE_MATH=UNCHANGED | "
            "PHYSICAL_OUTPUT_ROUTING=STAGE2E_COMPAT"
        )

    def _target_cb(self, robot_id: str, _msg: PoseStamped) -> None:
        self.target_wall[robot_id] = time.monotonic()

    def _status_cb(self, robot_id: str, msg: Vector3Stamped) -> None:
        self.status[robot_id] = FollowerStatus(
            error=abs(float(msg.vector.x)),
            e_long=float(msg.vector.y),
            e_lat=float(msg.vector.z),
            mode=str(msg.header.frame_id),
            wall=time.monotonic(),
        )

    def _fresh(self, robot_id: str, now: float) -> bool:
        item = self.status[robot_id]
        return item.wall > 0.0 and now - item.wall <= self.status_timeout

    def _lag_scale(self, lag: float, minimum: float) -> float:
        lag = max(0.0, float(lag))
        if lag <= self.lag_soft:
            return 1.0
        if lag >= self.lag_hard:
            return minimum
        if lag <= self.lag_medium:
            x = (lag - self.lag_soft) / max(1e-6, self.lag_medium - self.lag_soft)
            return 1.0 - 0.20 * smoothstep(x)
        x = (lag - self.lag_medium) / max(1e-6, self.lag_hard - self.lag_medium)
        return 0.80 - (0.80 - minimum) * smoothstep(x)

    @staticmethod
    def _slew(current: float, target: float, dt: float, down: float, up: float) -> float:
        rate = down if target < current else up
        delta = max(0.0, rate) * dt
        return clamp(target, current - delta, current + delta)

    def _publish(
        self,
        leader_target: float,
        r2_target: float,
        dt: float,
        *,
        terminal_sync: bool = False,
    ) -> None:
        leader_min = 0.30 if terminal_sync else 0.35
        leader_down = 1.80 if terminal_sync else self.pace_down
        self.current_leader_scale = self._slew(
            self.current_leader_scale,
            clamp(leader_target, leader_min, 1.0),
            dt,
            leader_down,
            self.pace_up,
        )
        self.current_r2_scale = self._slew(
            self.current_r2_scale,
            clamp(r2_target, 0.55, 1.0),
            dt,
            self.pace_down,
            self.pace_up,
        )
        msg = Float64()
        msg.data = self.current_leader_scale
        self.leader_pace_pub.publish(msg)
        # SELECTED-LEADER STAGE 2F-B2
        #
        # Historical current_r2_scale == logical F1 scale.
        # The selected leader and logical F2 receive transparent 1.0 on their
        # FormationController entry-speed inputs.
        leader_id, f1_id, f2_id = self.role_order

        for robot_id in self.robot_ids:
            pace_msg = Float64()
            pace_msg.data = (
                self.current_r2_scale
                if robot_id == f1_id
                else 1.0
            )
            self.entry_speed_pubs[robot_id].publish(pace_msg)
        terminal = Bool()
        terminal.data = False
        self.leader_terminal_pub.publish(terminal)

    def _publish_terminal_unscaled_v1_15(self) -> None:
        """Release all formation pace scaling immediately during terminal yaw mirror."""
        self.current_leader_scale = 1.0
        self.current_r2_scale = 1.0
        msg = Float64()
        msg.data = 1.0
        self.leader_pace_pub.publish(msg)

        for publisher in self.entry_speed_pubs.values():
            follower_msg = Float64()
            follower_msg.data = 1.0
            publisher.publish(follower_msg)
        terminal = Bool()
        terminal.data = False
        self.leader_terminal_pub.publish(terminal)

    def _reset_active_state(self) -> None:
        self.startup_complete = False
        self.startup_good_since = 0.0
        self.current_leader_scale = 1.0
        self.current_r2_scale = 1.0

    def _tick(self) -> None:
        now = time.monotonic()
        dt = clamp(now - self.last_tick, 0.001, 0.25)
        self.last_tick = now

        # SELECTED-LEADER STAGE 2F-A
        #
        # Target heartbeats are the mission-active authority. Only the two
        # current followers are considered; the retained selected-leader topic
        # is role configuration, not an activity signal.
        leader_id, f1_id, f2_id = self.role_order

        active_now = any(
            self.target_wall[robot_id] > 0.0
            and now - self.target_wall[robot_id] <= self.target_timeout
            for robot_id in (f1_id, f2_id)
        )

        if active_now and not self.f2_active:
            self.f2_active = True
            self._reset_active_state()
            self.get_logger().warning(
                "OMOKAI CANONICAL R1 TRAIL HYBRID MISSION START | "
                "R1=NORMAL_NAV2 | R2=R1_S-0.50 | "
                "R3=min(R1_S-1.00,R2_ACTUAL_S-0.50) | "
                "continuous_start=TRUE | predictive=FALSE | capture_handoff=FALSE"
            )
        elif not active_now and self.f2_active:
            self.f2_active = False
            self.startup_complete = False
            self.startup_good_since = 0.0
            self.terminal_sync_active_v1_13 = False
            self.obstacle_rejoin_active_v1_13 = False
            self.preterminal_slot_settle_active_v1_16 = False
            self.get_logger().warning(
                "OMOKAI CANONICAL R1 TRAIL HYBRID MISSION END | pace=RESTORE_1.0"
            )

        if not active_now:
            self._publish(1.0, 1.0, dt)
            return

        # SELECTED-LEADER STAGE 2F-A
        #
        # Historical variable names are intentionally retained:
        #   s2/fresh2 == logical F1
        #   s3/fresh3 == logical F2
        #
        # This keeps the accepted V1.6/S1C/S1D/S1N pace mathematics intact.
        fresh2 = self._fresh(f1_id, now)
        fresh3 = self._fresh(f2_id, now)
        s2 = self.status[f1_id]
        s3 = self.status[f2_id]

        terminal_sync = (
            fresh2
            and fresh3
            and s2.mode == "HYBRID_TERMINAL_YAW_ONLY"
            and s3.mode == "HYBRID_TERMINAL_YAW_ONLY"
        )
        self.terminal_sync_active_v1_13 = terminal_sync

        # V1.13: two exceptional pacing overlays only. Neither changes the
        # normal V1.6 trail geometry, catch-up speeds, or Collision Monitor.
        if terminal_sync:
            # OMOKAI_F2_HYBRID_V1_15_R1_NATURAL_TERMINAL_SPEED
            #
            # The formation layer must not slow Robot 1 during its final Nav2
            # rotation. Publish scale=1.0 immediately for R1/R2/R3 so the existing
            # entry pace proxies become transparent. FormationController then
            # mirrors the same live R1 angular sample directly to BOTH followers.
            self._publish_terminal_unscaled_v1_15()
            if now - self.last_log >= 0.50:
                self.last_log = now
                self.get_logger().warning(
                    "OMOKAI HYBRID V1.15 NATURAL TERMINAL YAW MIRROR | "
                    f"R2_yaw={s2.error:.3f}rad | R3_yaw={s3.error:.3f}rad | "
                    "R1_scale=1.00 | R2_scale=1.00 | R3_scale=1.00 | "
                    "R1=NATURAL_NAV2_UNSCALED | "
                    "followers=DIRECT_SAME_R1_ANGULAR_SAMPLE | "
                    "terminal_linear=ZERO"
                )
            return

        # V1.17: NO PRETERMINAL R1 HOLD. Robot 1 remains under normal Nav2 and
        # the proven V1.6 positive-longitudinal pace logic below while the
        # follower controllers perform moving-terminal synchronization.
        if self.obstacle_rejoin_active_v1_13:
            self._publish(0.35, 0.55, dt)
            if now - self.last_log >= 0.50:
                self.last_log = now
                self.get_logger().warning(
                    "OMOKAI HYBRID V1.13 REJOIN PACE ACTIVE | "
                    f"applied=R1:{self.current_leader_scale:.2f},R2:{self.current_r2_scale:.2f} | "
                    "R3_reserve=1.00 | true_hold=FALSE"
                )
            return

        # V1.4 SMOOTH FAST MERGE:
        # Keep startup completion diagnostics, but do NOT artificially reduce R1 while the
        # 1.20 m spawn-to-canonical morph is still in HYBRID_ACQUIRE. During
        # ACQUIRE, e_long/e_lat can be near zero simply because the moving
        # reference is still biased toward the spawn pose. Releasing on those
        # artificial near-zero errors was the V1.3 early-release bug.
        #
        # Once both followers have completed the morph, require a moderate
        # total canonical error plus small positive longitudinal lag for 1.0 s.
        # V1.15: lateral error is verification-only. It never throttles convoy speed;
        # the normal positive-longitudinal-lag hierarchy remains the pace owner.
        # ================================================================
        # OMOKAI_F2_V1_17_4_S1N_PHYSICAL_MERGE_CONFIRM
        #
        # S1K's ~0.08 m condition is an OWNERSHIP HANDOFF, not proof that
        # the follower is physically centered. S1M is deliberately allowed
        # to take steering authority at that early handoff and finish the
        # convergence with its single owned-trail pure-pursuit controller.
        #
        # CENTERLINE_READY is now stricter: BOTH followers must remain within
        # 3.5 cm laterally for the already-existing startup stability window.
        #
        # We intentionally do NOT add a yaw gate here. The old strict-yaw
        # capture delayed ownership and allowed centerline crossing. Heading
        # convergence remains S1M's job; this gate verifies physical contact
        # with the centerline before full startup release.
        # ================================================================
        s1n_physical_merge_lateral_m = 0.035

        s1n_physical_merge_good = (
            fresh2
            and fresh3
            and abs(s2.e_lat) <= s1n_physical_merge_lateral_m
            and abs(s3.e_lat) <= s1n_physical_merge_lateral_m
        )

        startup_good = (
            fresh2
            and fresh3
            and s2.mode in ("HYBRID_TRACK", "HYBRID_CATCHUP")
            and s3.mode in ("HYBRID_TRACK", "HYBRID_CATCHUP")
            and s2.error <= self.startup_release_error
            and s3.error <= self.startup_release_error
            and abs(s2.e_lat) <= self.startup_release_lateral
            and abs(s3.e_lat) <= self.startup_release_lateral
            and s1n_physical_merge_good
            and max(0.0, s2.e_long) <= self.startup_release_lag
            and max(0.0, s3.e_long) <= self.startup_release_lag
        )
        if not self.startup_complete:
            if startup_good:
                if self.startup_good_since <= 0.0:
                    self.startup_good_since = now
                elif now - self.startup_good_since >= self.startup_release_stable:
                    self.startup_complete = True
                    self.startup_good_since = 0.0

                    self.get_logger().warning(
                        "OMOKAI S1N PHYSICAL TRAIL MERGE CONFIRMED | "
                        f"R2_lat={s2.e_lat:.3f} | R3_lat={s3.e_lat:.3f} | "
                        f"physical_lat_limit={s1n_physical_merge_lateral_m:.3f}m | "
                        f"stable_sec={self.startup_release_stable:.2f} | "
                        "S1K_HANDOFF_LIMIT_UNCHANGED=0.08m | "
                        "S1M_STEERING_UNCHANGED=TRUE"
                    )

                    self.get_logger().warning(
                        "OMOKAI CANONICAL HYBRID STARTUP RELEASED V1.14 | "
                        "acquisition_complete=TRUE | centerline_ready=TRUE | "
                        "S1N_physical_merge_confirmed=TRUE | "
                        f"handoff_lat_limit={self.startup_release_lateral:.2f}m | "
                        f"physical_merge_lat_limit={s1n_physical_merge_lateral_m:.3f}m | "
                        f"error_limit={self.startup_release_error:.2f}m | "
                        "positive_longitudinal_lag_ready=TRUE | "
                        "leader_can_return_to_100pct=TRUE"
                    )
            else:
                self.startup_good_since = 0.0

        lag2 = max(0.0, s2.e_long) if fresh2 else 0.0
        lag3 = max(0.0, s3.e_long) if fresh3 else 0.0
        r2_to_leader = self._lag_scale(lag2, self.r2_leader_min) if fresh2 else self.startup_scale
        r3_to_leader = self._lag_scale(lag3, self.r3_leader_min) if fresh3 else self.startup_scale
        r3_to_r2 = self._lag_scale(lag3, self.r3_r2_min) if fresh3 else 0.85

        # OMOKAI_F2_HYBRID_V1_14_STARTUP_CENTERLINE_PACING
        #
        # During ACQUIRE/CATCHUP only, preserve a modest speed advantage for the
        # followers while their lateral error is still visible. This is never a
        # hold and never applies after startup_complete. It lets R2/R3 actually
        # form the single-file column before the convoy returns to full V1.6 pace.
        align2 = self._merge_alignment_scale_v1_14(s2.e_lat) if fresh2 else 0.72
        align3 = self._merge_alignment_scale_v1_14(s3.e_lat) if fresh3 else 0.72
        if self.startup_complete:
            # OMOKAI_F2_V1_17_4_S1D_POST_MERGE_TURN_LOCK
            #
            # The column is already formed. From this point onward we preserve
            # the exact canonical R1 travelled trail and the existing 0.50 m
            # / 1.00 m slot definitions.
            #
            # On straight trail sections the scale remains 1.00.
            #
            # If a follower begins developing lateral trail error in a bend,
            # reduce only the convoy pace. This gives the follower enough
            # translational/angular reserve to remain attached to its exact
            # historical slot instead of visually opening out of formation.
            #
            # R1 is governed by the worst follower.
            # R2 is additionally governed by R3 so the rear slot stays closed.
            # R3 remains the full-authority recovery member.
            #
            # No target geometry, curvature, steering gain or slot is changed.

            turn_lock_r2_v1_17_4_s1d = (
                self._turn_lock_scale_v1_17_4_s1d(s2.e_lat)
                if fresh2 else 1.0
            )

            turn_lock_r3_v1_17_4_s1d = (
                self._turn_lock_scale_v1_17_4_s1d(s3.e_lat)
                if fresh3 else 1.0
            )

            startup_target = min(
                turn_lock_r2_v1_17_4_s1d,
                turn_lock_r3_v1_17_4_s1d,
            )

            r2_alignment_target = turn_lock_r3_v1_17_4_s1d

            if startup_target < 0.999 or r2_alignment_target < 0.999:
                startup_phase_v1_17_4_s1c = "COLUMN_LOCKED_TURN_GUARD"
            else:
                startup_phase_v1_17_4_s1c = "COLUMN_LOCKED"

        else:
            turn_lock_r2_v1_17_4_s1d = 1.0
            turn_lock_r3_v1_17_4_s1d = 1.0
            # OMOKAI_F2_V1_17_4_S1C_RESERVED_MIDDLE_ROLLING_ENTRY
            #
            # R1 is the trail creator. Do not slow R1 merely because R2/R3
            # are still laterally displaced from the R1 travelled trail.
            #
            # IMPORTANT:
            # R1 is NOT unrestricted. The existing positive longitudinal
            # lag guards below (r2_to_leader / r3_to_leader) remain the
            # safety authority. If either follower genuinely falls behind
            # along the trail, R1 is still paced smoothly.
            #
            # R3 remains at its existing full 1.00 speed scale and its C++
            # controller keeps its canonical third slot:
            #
            #     R1 trail - 1.00 m
            #
            # Actual R2 can only push R3 farther backward, never forward
            # into R2's reserved -0.50 m slot.
            #
            # R2 intentionally retains the existing align3 pacing. While
            # R3 is still crossing into the third slot, R2 moves but with
            # reduced authority. As R3 reaches the trail, align3 rises
            # smoothly toward 1.00 and R2 is progressively released into
            # its reserved middle slot.
            #
            # This is a rolling merge, not a hold/stage/handoff.

            startup_target = self.startup_scale
            r2_alignment_target = align3

            if fresh3 and abs(s3.e_lat) > 0.18:
                startup_phase_v1_17_4_s1c = "R1_LEAD_R3_THIRD_SLOT"
            elif fresh3 and abs(s3.e_lat) > self.startup_release_lateral:
                startup_phase_v1_17_4_s1c = "R3_THIRD_SLOT_SETTLING"
            elif fresh2 and abs(s2.e_lat) > self.startup_release_lateral:
                startup_phase_v1_17_4_s1c = "R2_INSERT_RESERVED_MIDDLE"
            else:
                startup_phase_v1_17_4_s1c = "COLUMN_SETTLING"

        # Preserve the proven V1.6 longitudinal safety hierarchy.
        #
        # Lateral error no longer throttles R1.
        # Genuine positive longitudinal lag still can.
        leader_target = min(startup_target, r2_to_leader, r3_to_leader)

        # R2 continues moving throughout startup, but R3 alignment provides
        # the existing smooth reservation mechanism for the middle slot.
        r2_target = min(r3_to_r2, r2_alignment_target)

        self._publish(leader_target, r2_target, dt)

        if now - self.last_log >= 1.0:
            self.last_log = now
            self.get_logger().info(
                "OMOKAI CANONICAL HYBRID PACE | "
                f"startup_complete={self.startup_complete} | "
                f"R2={s2.mode if fresh2 else 'STALE'}:err={s2.error if fresh2 else math.nan:.3f},"
                f"e_long={s2.e_long if fresh2 else math.nan:.3f},e_lat={s2.e_lat if fresh2 else math.nan:.3f} | "
                f"R3={s3.mode if fresh3 else 'STALE'}:err={s3.error if fresh3 else math.nan:.3f},"
                f"e_long={s3.e_long if fresh3 else math.nan:.3f},e_lat={s3.e_lat if fresh3 else math.nan:.3f} | "
                f"targets=R1:{leader_target:.2f},R2:{r2_target:.2f},R3:1.00 | "
                f"applied=R1:{self.current_leader_scale:.2f},R2:{self.current_r2_scale:.2f} | "
                f"startup_align=R2:{align2:.2f},R3:{align3:.2f} | "
                f"turn_lock=R2:{turn_lock_r2_v1_17_4_s1d:.2f},"
                f"R3:{turn_lock_r3_v1_17_4_s1d:.2f} | "
                f"S1C_phase={startup_phase_v1_17_4_s1c} | "
                "pace_axis=POSITIVE_E_LONG_ONLY_AFTER_MERGE | "
                "startup_lateral_pacing=TRUE_ONLY_UNTIL_CENTERLINE_READY | hold=FALSE"
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PredictiveFormationEntryManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
