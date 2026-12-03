import numpy as np
import matplotlib.pyplot as plt

position = np.array([0,0])
heading = 0
lookAheadDist = 500
path = np.array([[0,0], [0,10000], [10000,10000], [10000,0]])
segmentIndex = 0

def dist(p1, p2):
    return np.linalg.norm(p1-p2)

def checkPoint(point, l1, l2):
    minX = np.min([l1[0], l2[0]])
    maxX = np.max([l1[0], l2[0]])
    minY = np.min([l1[1], l2[1]])
    maxY = np.max([l1[1], l2[1]])
    if (point[0] >= minX and point[0] <= maxX and point[1] >= minY and point[1] <= maxY):
        return point
    else:
        return None

def circleIntersection(currentPos, l1, l2, lookAheadDist):
    segment = l2 - l1
    a = np.dot(segment, segment)
    if a == 0:
        return 0, []

    offset = l1 - currentPos #vector from car to first point on segment
    b = 2 * np.dot(offset, segment)
    c = np.dot(offset, offset) - lookAheadDist**2
    discriminant = b**2 - 4 * a * c
    tolerance = np.finfo(float).eps * max(b**2, abs(4 * a * c), 1.0) * 16 #builds in tolerance in case we get tiny negative values
    if discriminant < -tolerance:
        return 0, []

    root = np.sqrt(max(discriminant, 0.0))
    if root <= np.sqrt(tolerance):
        parameters = [-b / (2 * a)]
    else:
        parameters = [(-b - root) / (2 * a), (-b + root) / (2 * a)]

    solutions = []
    for parameter in parameters:
        if 0 <= parameter <= 1:
            point = l1 + parameter * segment
            bounded_point = checkPoint(point, l1, l2)
            if bounded_point is not None:
                solutions.append(np.asarray(bounded_point, dtype=float))

    return len(solutions), solutions

def updatePoint(path, currentPos, lookAheadDist, segmentIndex, heading=None):
    if len(path) < 2:
        return np.asarray(path[0], dtype=float) if len(path) else None

    start_index = min(max(int(segmentIndex), 0), len(path) - 2)
    if heading is not None:
        heading_radians = np.radians(heading)
        forward = np.array([np.cos(heading_radians), np.sin(heading_radians)])

    for i in range(start_index, len(path) - 1):
        numSol, sol = circleIntersection(currentPos, path[i], path[i+1], lookAheadDist)
        if numSol == 0:
            continue

        pt = min(sol, key=lambda point: dist(point, path[i+1])) #if there are 2 solutions, select the one closest to the end of the path
        if heading is not None and np.dot(pt - currentPos, forward) < -1e-9:
            continue # if we have a negative dot product (that is, the point is behind the car), reject point
        if dist(pt, path[i+1]) < dist(currentPos, path[i+1]):
            return pt # return the point if it is closer to the end of the path than our car is, if not, check the next segment

    return np.asarray(path[min(start_index + 1, len(path) - 1)], dtype=float) # as a fallback, return the endpoint of the next segment or the endpoint of the path if at the end

def returnAngleDif(pt, heading):
    bearing = np.degrees(np.arctan2(pt[1], pt[0]))
    return (bearing - heading + 180) % 360 - 180

def purePursuitStep(path, currentPos, lookAheadDist, segmentIndex, heading):
    pt = updatePoint(path, currentPos, lookAheadDist, segmentIndex, heading)
    return pt, returnAngleDif(pt - currentPos, heading)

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