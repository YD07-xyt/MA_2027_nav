#!/usr/bin/env python3
"""Bridge Nav2 RViz2 panel (Navigation 2 / Nav2 Goal) to ma_nav topics.

Unlock Nav2Panel in RViz2 without running Nav2 stack or modifying ma_nav C++:
- Responds active to lifecycle_manager_{navigation,localization}/{is_active,manage_nodes}
- Exposes Nav2 action servers:
    * /navigate_through_poses -> nav_msgs/msg/Path on /goal_poses
    * /follow_waypoints       -> nav_msgs/msg/Path on /goal_poses
    * /navigate_to_pose       -> geometry_msgs/msg/PoseStamped on /goal_pose
- Tracks /ma_nav/nav_feedback (0=IDLE, 1=RUNNING, 2=FAILED, 3=SUCCESSED)
  so Nav2Panel reflects running/succeeded/failed/canceled status.
"""

import argparse
import sys
import threading
import time
from typing import List, Optional

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowWaypoints, NavigateThroughPoses, NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import Path
from std_msgs.msg import Int16
from std_srvs.srv import Trigger


NAV_FEEDBACK_IDLE = 0
NAV_FEEDBACK_RUNNING = 1
NAV_FEEDBACK_FAILED = 2
NAV_FEEDBACK_SUCCEEDED = 3


class Nav2RvizWaypointBridge(Node):
    def __init__(
        self,
        waypoints_topic: str,
        goal_topic: str,
        feedback_topic: str,
        default_frame: str,
        wait_feedback: bool,
    ) -> None:
        super().__init__("nav2_rviz_waypoint_bridge")

        self._default_frame = default_frame
        self._wait_feedback = wait_feedback
        self._cb_group = ReentrantCallbackGroup()

        self._waypoints_pub = self.create_publisher(Path, waypoints_topic, 10)
        self._goal_pub = self.create_publisher(PoseStamped, goal_topic, 10)
        self._feedback_sub = self.create_subscription(
            Int16,
            feedback_topic,
            self._on_nav_feedback,
            10,
            callback_group=self._cb_group,
        )

        # Unlock Nav2Panel indicators and buttons without running Nav2 lifecycle_manager.
        for mgr in ("lifecycle_manager_navigation", "lifecycle_manager_localization"):
            self.create_service(
                Trigger,
                f"/{mgr}/is_active",
                self._on_is_active,
                callback_group=self._cb_group,
            )
            self.create_service(
                ManageLifecycleNodes,
                f"/{mgr}/manage_nodes",
                self._on_manage_nodes,
                callback_group=self._cb_group,
            )

        self._state_lock = threading.Lock()
        self._state_cond = threading.Condition(self._state_lock)
        self._active_task_id = 0
        self._saw_running = False
        self._terminal_feedback: Optional[int] = None

        self._through_poses_server = ActionServer(
            self,
            NavigateThroughPoses,
            "navigate_through_poses",
            execute_callback=self._execute_through_poses,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=self._cb_group,
        )
        self._follow_waypoints_server = ActionServer(
            self,
            FollowWaypoints,
            "follow_waypoints",
            execute_callback=self._execute_follow_waypoints,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=self._cb_group,
        )
        self._to_pose_server = ActionServer(
            self,
            NavigateToPose,
            "navigate_to_pose",
            execute_callback=self._execute_to_pose,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=self._cb_group,
        )

        self.get_logger().info(
            f"Nav2 RViz bridge ready: actions -> waypoints={waypoints_topic}, "
            f"goal={goal_topic}, feedback={feedback_topic}, default_frame={default_frame}"
        )

    def _on_is_active(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        res.success = True
        res.message = "ma_nav bridge active"
        return res

    def _on_manage_nodes(
        self, _req: ManageLifecycleNodes.Request, res: ManageLifecycleNodes.Response
    ) -> ManageLifecycleNodes.Response:
        res.success = True
        return res

    def _on_goal(self, _goal_request) -> GoalResponse:
        return GoalResponse.ACCEPT

    def _on_cancel(self, _goal_handle) -> CancelResponse:
        with self._state_cond:
            self._state_cond.notify_all()
        return CancelResponse.ACCEPT

    def _on_nav_feedback(self, msg: Int16) -> None:
        code = int(msg.data)
        with self._state_cond:
            if code == NAV_FEEDBACK_RUNNING:
                self._saw_running = True
            elif code in (NAV_FEEDBACK_SUCCEEDED, NAV_FEEDBACK_FAILED):
                self._terminal_feedback = code
                self._state_cond.notify_all()

    def _begin_task(self) -> int:
        with self._state_cond:
            self._active_task_id += 1
            self._saw_running = False
            self._terminal_feedback = None
            self._state_cond.notify_all()
            return self._active_task_id

    def _normalize_pose(self, pose: PoseStamped, now_msg) -> PoseStamped:
        out = PoseStamped()
        out.header.stamp = now_msg
        out.header.frame_id = pose.header.frame_id or self._default_frame
        out.pose = pose.pose
        return out

    def _publish_waypoints(self, poses: List[PoseStamped]) -> int:
        now_msg = self.get_clock().now().to_msg()
        path = Path()
        path.header.stamp = now_msg
        path.header.frame_id = (poses[0].header.frame_id if poses else "") or self._default_frame
        path.poses = [self._normalize_pose(p, now_msg) for p in poses]
        self._waypoints_pub.publish(path)
        self.get_logger().info(
            f"Forwarded {len(path.poses)} waypoints to {self._waypoints_pub.topic_name} "
            f"(frame={path.header.frame_id})"
        )
        return len(path.poses)

    def _publish_single_goal(self, pose: PoseStamped) -> None:
        now_msg = self.get_clock().now().to_msg()
        msg = self._normalize_pose(pose, now_msg)
        self._goal_pub.publish(msg)
        self.get_logger().info(
            f"Forwarded single goal ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}) "
            f"to {self._goal_pub.topic_name} (frame={msg.header.frame_id})"
        )

    def _wait_for_completion(self, goal_handle, task_id: int) -> str:
        """Return one of: 'succeeded', 'failed', 'canceled', 'preempted'."""
        if not self._wait_feedback:
            return "succeeded"

        start_t = time.monotonic()
        # Ignore stale SUCCESSED/FAILED published before ma_nav enters RUNNING,
        # unless a short grace window elapses (e.g., already at goal).
        grace_sec = 0.6

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                return "canceled"
            with self._state_cond:
                if self._active_task_id != task_id:
                    return "preempted"
                term = self._terminal_feedback
                saw_running = self._saw_running
                if term is not None and (saw_running or (time.monotonic() - start_t) >= grace_sec):
                    return "succeeded" if term == NAV_FEEDBACK_SUCCEEDED else "failed"
                self._state_cond.wait(timeout=0.1)
        return "canceled"

    def _finish_goal(self, goal_handle, outcome: str) -> None:
        if outcome == "canceled":
            goal_handle.canceled()
        elif outcome == "succeeded":
            goal_handle.succeed()
        else:
            goal_handle.abort()

    def _execute_through_poses(self, goal_handle) -> NavigateThroughPoses.Result:
        poses = list(goal_handle.request.poses)
        if not poses:
            self.get_logger().warn("Rejected empty NavigateThroughPoses goal")
            goal_handle.abort()
            return NavigateThroughPoses.Result()

        task_id = self._begin_task()
        self._publish_waypoints(poses)
        outcome = self._wait_for_completion(goal_handle, task_id)
        self._finish_goal(goal_handle, outcome)
        return NavigateThroughPoses.Result()

    def _execute_follow_waypoints(self, goal_handle) -> FollowWaypoints.Result:
        poses = list(goal_handle.request.poses)
        if not poses:
            self.get_logger().warn("Rejected empty FollowWaypoints goal")
            goal_handle.abort()
            return FollowWaypoints.Result()

        task_id = self._begin_task()
        self._publish_waypoints(poses)
        outcome = self._wait_for_completion(goal_handle, task_id)
        self._finish_goal(goal_handle, outcome)
        return FollowWaypoints.Result()

    def _execute_to_pose(self, goal_handle) -> NavigateToPose.Result:
        task_id = self._begin_task()
        self._publish_single_goal(goal_handle.request.pose)
        outcome = self._wait_for_completion(goal_handle, task_id)
        self._finish_goal(goal_handle, outcome)
        return NavigateToPose.Result()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Bridge Nav2 RViz2 panel actions to ma_nav /goal_poses and /goal_pose topics."
    )
    parser.add_argument("--waypoints-topic", default="/goal_poses", help="ma_nav multi-waypoint Path topic")
    parser.add_argument("--goal-topic", default="/goal_pose", help="ma_nav single-goal PoseStamped topic")
    parser.add_argument("--feedback-topic", default="/ma_nav/nav_feedback", help="ma_nav Int16 feedback topic")
    parser.add_argument("--frame-id", default="world", help="Fallback frame_id when incoming pose frame is empty")
    parser.add_argument(
        "--fire-and-forget",
        action="store_true",
        help="Mark Nav2 action succeeded immediately after publishing instead of waiting for /ma_nav/nav_feedback",
    )
    return parser.parse_args(remove_ros_args(args=sys.argv)[1:])


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = Nav2RvizWaypointBridge(
        waypoints_topic=args.waypoints_topic,
        goal_topic=args.goal_topic,
        feedback_topic=args.feedback_topic,
        default_frame=args.frame_id,
        wait_feedback=not args.fire_and_forget,
    )
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
