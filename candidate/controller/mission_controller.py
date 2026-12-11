
"""
PROJECT ATLAS - Level 1
Dynamic pick-and-place controller with obstacle-aware route candidates.
"""

import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "sdk" / "python"))

from atlas_client import AtlasClient


def get_data(response, operation):
    if not response.get("ok"):
        raise RuntimeError(f"{operation} failed: {response}")
    return response.get("data", {})


def move_safely(client, position, yaw=0.0):
    """Move to a pose only after checking the complete joint-space segment."""

    print(f"\n[MOVE] Target: {position}", flush=True)

    pose = client.create_top_down_pose(position, yaw)

    current_joints = get_data(
        client.get_joint_positions(),
        "Read current joints"
    )

    ik = get_data(
        client.solve_ik(pose, {"seedJoints": current_joints}),
        "Inverse kinematics"
    )

    target_joints = ik["joints"]

    collision = get_data(
        client.check_collision({
            "fromJoints": current_joints,
            "toJoints": target_joints
        }),
        "Collision check"
    )

    if collision.get("colliding"):
        raise RuntimeError(f"Unsafe movement rejected: {collision}")

    get_data(
        client.move_to_pose(
            pose,
            {"mode": "joint", "speedScale": 0.4}
        ),
        "Move to pose"
    )

    print(f"[MOVE] Completed: {position}", flush=True)


def pick_object(client, obj):
    """Pick the detected object and recover from one transient slip."""

    position = obj["position"]
    yaw = obj.get("yaw", 0.0)
    size = obj.get("size", [0.07, 0.07, 0.08])

    clearance = max(0.14, size[2] * 2.5)

    approach = [
        position[0],
        position[1],
        position[2] + clearance
    ]

    print("[PICK] Moving above object", flush=True)
    move_safely(client, approach, yaw)

    print("[PICK] Moving to grasp position", flush=True)
    move_safely(client, position, yaw)

    for attempt in range(2):
        response = client.close_gripper()

        if not response.get("ok"):
            if response.get("code") == "GRIPPER_SLIP_FAULT":
                print("[RECOVERY] Gripper slip; reopening", flush=True)
                get_data(client.open_gripper(), "Reopen gripper")
                continue

            get_data(response, "Close gripper")

        gripper = get_data(
            client.inspect_gripper(),
            "Inspect gripper"
        )

        if gripper.get("holdingObjectId") == obj["id"]:
            print("[PICK] Object successfully grasped", flush=True)
            move_safely(client, approach, yaw)
            return

        print("[RECOVERY] Object not held; retrying", flush=True)
        get_data(client.open_gripper(), "Open gripper")

    raise RuntimeError("Unable to grasp object after retries")



def make_candidate_routes(start, target, obstacles, workspace):
    """Generate several obstacle-aware detours from detected geometry.

    The planner deliberately proposes alternatives rather than assuming that
    the closest geometric route is reachable. transfer_safely() checks every
    waypoint with IK and every joint-space segment with the collision checker.
    """

    if not obstacles:
        # With no obstacles, a direct elevated transfer is sufficient.
        transit_z = max(start[2], target[2])
        points = [
            [start[0], start[1], transit_z],
            [target[0], target[1], transit_z],
            target,
        ]
        return [("direct", points)]

    min_x = float("inf")
    max_x = float("-inf")
    min_y = float("inf")
    max_y = float("-inf")
    max_z = float("-inf")
    has_tall_cylinder = False

    for obstacle in obstacles:
        position = obstacle["position"]
        obstacle_type = obstacle.get("type", "").lower()

        if obstacle_type == "cylinder":
            radius = float(obstacle["radius"])
            height = float(obstacle["height"])

            min_x = min(min_x, position[0] - radius)
            max_x = max(max_x, position[0] + radius)
            min_y = min(min_y, position[1] - radius)
            max_y = max(max_y, position[1] + radius)
            max_z = max(max_z, position[2] + height / 2)
            has_tall_cylinder = True
        else:
            size = obstacle["size"]

            min_x = min(min_x, position[0] - size[0] / 2)
            max_x = max(max_x, position[0] + size[0] / 2)
            min_y = min(min_y, position[1] - size[1] / 2)
            max_y = max(max_y, position[1] + size[1] / 2)
            max_z = max(max_z, position[2] + size[2] / 2)

    # A tall obstacle should be bypassed horizontally. For lower obstacles,
    # also offer a higher transit level; collision checking remains authoritative.
    if has_tall_cylinder:
        transit_heights = [max(start[2], target[2]) + 0.05]
    else:
        transit_heights = [
            max(start[2], target[2], max_z + 0.12),
            max(start[2], target[2], max_z + 0.20),
        ]

    # Increasing clearances let the planner try a compact route first, then
    # wider routes if the arm or carried object clips the obstacle.
    margins = (0.12, 0.18, 0.24, 0.30)

    routes = []
    seen = set()

    def add_route(name, points):
        # Reject points outside the documented workspace.
        valid = all(
            workspace["xMin"] <= point[0] <= workspace["xMax"]
            and workspace["yMin"] <= point[1] <= workspace["yMax"]
            and workspace["zMin"] <= point[2] <= workspace["zMax"]
            for point in points
        )
        if not valid:
            return

        # Avoid duplicate routes when multiple margins produce the same point.
        signature = tuple(
            tuple(round(value, 4) for value in point)
            for point in points
        )
        if signature in seen:
            return

        seen.add(signature)
        routes.append((name, points))

    for transit_z in transit_heights:
        for margin in margins:
            # Detour to the left or right of the full detected obstacle envelope.
            for side, offset in (
                ("left", min_x - margin),
                ("right", max_x + margin),
            ):
                points = [
                    [start[0], start[1], transit_z],
                    [offset, start[1], transit_z],
                    [offset, target[1], transit_z],
                    [target[0], target[1], transit_z],
                    target,
                ]
                add_route(f"{side}_m{margin:.2f}_z{transit_z:.2f}", points)

            # Also generate Y-side alternatives. These are useful for obstacles
            # whose geometry blocks an X-side detour but leaves a Y corridor.
            for side, offset in (
                ("negative_y", min_y - margin),
                ("positive_y", max_y + margin),
            ):
                points = [
                    [start[0], start[1], transit_z],
                    [start[0], offset, transit_z],
                    [target[0], offset, transit_z],
                    [target[0], target[1], transit_z],
                    target,
                ]
                add_route(f"{side}_m{margin:.2f}_z{transit_z:.2f}", points)

    return routes


def transfer_safely(client, destination, obstacles, workspace, yaw=0.0):
    """Find a candidate route whose every joint-space segment is collision-free."""

    tcp = get_data(
        client.get_end_effector_pose(),
        "Read current TCP pose"
    )

    start = tcp["position"]
    target = destination

    current_joints = get_data(
        client.get_joint_positions(),
        "Read transfer starting joints"
    )

    routes = make_candidate_routes(
        start,
        target,
        obstacles,
        workspace
    )

    if not routes:
        raise RuntimeError("No candidate routes inside workspace")

    for route_name, points in routes:
        print(f"[PLANNER] Checking route: {route_name}", flush=True)

        previous_joints = current_joints
        planned_joints = []
        route_safe = True

        try:
            for point in points:
                pose = client.create_top_down_pose(point, yaw)

                ik = get_data(
                    client.solve_ik(
                        pose,
                        {"seedJoints": previous_joints}
                    ),
                    "Route inverse kinematics"
                )

                next_joints = ik["joints"]

                collision = get_data(
                    client.check_collision({
                        "fromJoints": previous_joints,
                        "toJoints": next_joints
                    }),
                    "Route collision check"
                )

                if collision.get("colliding"):
                    print(
                        f"[PLANNER] {route_name} rejected: collision",
                        flush=True
                    )
                    route_safe = False
                    break

                planned_joints.append(next_joints)
                previous_joints = next_joints

        except RuntimeError as error:
            print(
                f"[PLANNER] {route_name} rejected: {error}",
                flush=True
            )
            route_safe = False

        if not route_safe:
            continue

        # Recheck each segment before execution.
        print(f"[PLANNER] Executing {route_name}", flush=True)

        for joints in planned_joints:
            get_data(
                client.move_joints(
                    joints,
                    {"speedScale": 0.4}
                ),
                "Execute transfer waypoint"
            )

        print("[PLANNER] Transfer completed", flush=True)
        return

    raise RuntimeError(
        "No collision-free candidate route was found"
    )


def place_object(client, destination, obstacles, workspace, yaw=0.0):
    """Transfer to the destination, lower, and release."""

    position = destination["position"]
    clearance = 0.14

    approach = [
        position[0],
        position[1],
        position[2] + clearance
    ]

    print("[PLACE] Planning transfer to destination", flush=True)

    transfer_safely(
        client,
        approach,
        obstacles,
        workspace,
        yaw
    )

    print("[PLACE] Lowering object", flush=True)
    move_safely(client, position, yaw)

    get_data(
        client.open_gripper(),
        "Release object"
    )

    print("[PLACE] Object released", flush=True)

    move_safely(client, approach, yaw)


def run_mission(client):
    """Run a dynamically configured pick-and-place mission."""

    env = get_data(
        client.scan_environment(),
        "Environment scan"
    )

    print(f"[MISSION] Scenario: {env['scenarioId']}", flush=True)

    objects = env.get("objects", [])

    obj = next(
        (item for item in objects if item["id"] == "EM-01"),
        None
    )

    if obj is None:
        raise RuntimeError("EM-01 not found")

    measured = get_data(
        client.get_object_pose(obj["id"]),
        "Read object pose"
    )

    obj.update(measured)

    destination = env["destination"]
    obstacles = env.get("obstacles", [])
    workspace = env["workspace"]
    print("[DEBUG] Workspace:", workspace, flush=True)
    print("[DEBUG] Workspace limits:", workspace, flush=True)

    print("[MISSION] Object:", obj["position"], flush=True)
    print("[MISSION] Destination:", destination["position"], flush=True)
    print("[MISSION] Obstacles:", len(obstacles), flush=True)

    get_data(
        client.open_gripper(),
        "Initialize gripper"
    )

    pick_object(client, obj)

    place_object(
        client,
        destination,
        obstacles,
        workspace,
        obj.get("yaw", 0.0)
    )

    status = get_data(
        client.get_mission_status(),
        "Mission status"
    )

    print("[MISSION] Final status:", status, flush=True)

    if not status.get("success"):
        raise RuntimeError(
            f"Mission incomplete: {status.get('reason')}"
        )

    print("[MISSION] MISSION COMPLETED SUCCESSFULLY", flush=True)


if __name__ == "__main__":
    with AtlasClient() as atlas:
        run_mission(atlas)
