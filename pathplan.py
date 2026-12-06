import numpy as np
import matplotlib.pyplot as plt

position = np.array([0,0])
heading = 0
lookAheadDist = 2.5
path = np.array([[0,0], [0,5], [5,5], [5,0]])
segmentIndex = 0
from pathplanlite import dist, checkPoint, circleIntersection, updatePoint, returnAngleDif, purePursuitStep

# Animation settings use the same millimeter units as path and lookAheadDist.
from matplotlib import animation
from matplotlib.patches import Circle

speed = 600.0
dt = 0.05
wheelbase = 200.0
maxSteeringAngle = 15.0
proportionalGain = 1.0
frame_interval_ms = int(dt * 1000)
currentPos = np.asarray(position, dtype=float).copy()
currentHeading = float(heading)
lastFoundIndex = segmentIndex
finished = False

fig, ax = plt.subplots(figsize=(6, 6), dpi=40)
ax.plot(path[:, 0], path[:, 1], "--", color="grey", label="path")
trajectory_line, = ax.plot([], "-", color="orange", linewidth=2, label="trajectory")
heading_line, = ax.plot([], "-", color="red", linewidth=2, label="heading")
connection_line, = ax.plot([], "-", color="green", linewidth=1, label="lookahead")
pose, = ax.plot([], "o", color="black", markersize=8, label="robot")
lookahead_circle = Circle(
    currentPos,
    lookAheadDist,
    fill=False,
    color="gold",
    linestyle=":",
)
ax.add_patch(lookahead_circle)
ax.plot(*path[0], "o", color="blue", label="start")
ax.plot(*path[-1], "o", color="purple", label="end")
ax.set_aspect("equal", adjustable="box")
margin = max(lookAheadDist, 0.05 * np.ptp(path, axis=0).max())
ax.set_xlim(path[:, 0].min() - margin, path[:, 0].max() + margin)
ax.set_ylim(path[:, 1].min() - margin, path[:, 1].max() + margin)
ax.set_xlabel("x (mm)")
ax.set_ylabel("y (mm)")
ax.set_title("Pure pursuit path tracking (600 mm/s)")
ax.grid(True)
ax.legend(loc="best")
status_text = ax.text(0.02, 0.98, "", transform=ax.transAxes, va="top")

xs = [currentPos[0]]
ys = [currentPos[1]]
robot_length = lookAheadDist * 0.6


def init_animation():
    pose.set_data([currentPos[0]], [currentPos[1]])
    trajectory_line.set_data(xs, ys)
    status_text.set_text(
        f"heading: {currentHeading:.1f}° | wheelbase: {wheelbase:.0f} mm"
    )
    return pose, trajectory_line, heading_line, connection_line, lookahead_circle, status_text


def pure_pursuit_animation(_frame):
    global currentHeading, currentPos, finished, lastFoundIndex

    if finished:
        if anim.event_source is not None:
            anim.event_source.stop()
        return pose, trajectory_line, heading_line, connection_line, lookahead_circle, status_text

    end_distance = np.linalg.norm(path[-1] - currentPos)
    if end_distance <= speed * dt:
        currentPos[:] = path[-1]
        finished = True
        goal = path[-1]
        angle_offset = 0.0
        steering_angle = 0.0
    else:
        goal = updatePoint(
            path, currentPos, lookAheadDist, lastFoundIndex, currentHeading
        )
        angle_offset = purePursuitStep(
            path, currentPos, lookAheadDist, lastFoundIndex, currentHeading
        )
        for i in range(lastFoundIndex, len(path) - 1):
            if checkPoint(goal, path[i], path[i + 1]) is not None:
                lastFoundIndex = i
                break

        steering_angle = np.clip(
            proportionalGain * angle_offset,
            -maxSteeringAngle,
            maxSteeringAngle,
        )
        heading_radians = np.radians(currentHeading)
        steering_radians = np.radians(steering_angle)
        angular_velocity = speed * np.tan(steering_radians) / wheelbase
        midpoint_heading = heading_radians + angular_velocity * dt / 2
        currentPos += speed * dt * np.array(
            [np.cos(midpoint_heading), np.sin(midpoint_heading)]
        )
        currentHeading = np.degrees(
            (heading_radians + angular_velocity * dt) % (2 * np.pi)
        )

    xs.append(currentPos[0])
    ys.append(currentPos[1])
    pose.set_data([currentPos[0]], [currentPos[1]])
    trajectory_line.set_data(xs, ys)
    heading_line.set_data(
        [
            currentPos[0],
            currentPos[0] + robot_length * np.cos(np.radians(currentHeading)),
        ],
        [
            currentPos[1],
            currentPos[1] + robot_length * np.sin(np.radians(currentHeading)),
        ],
    )
    connection_line.set_data([currentPos[0], goal[0]], [currentPos[1], goal[1]])
    lookahead_circle.center = currentPos
    status_text.set_text(
        f"heading error: {angle_offset:+.1f}° | steering: {steering_angle:+.1f}°"
    )
    return pose, trajectory_line, heading_line, connection_line, lookahead_circle, status_text


anim = animation.FuncAnimation(
    fig,
    pure_pursuit_animation,
    frames=int(
        np.ceil(
            np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1))
            / (speed * dt)
            * 1.25
        )
    ),
    init_func=init_animation,
    interval=frame_interval_ms,
    repeat=False,
    cache_frame_data=False,
)

if __name__ == "__main__":
    plt.show()