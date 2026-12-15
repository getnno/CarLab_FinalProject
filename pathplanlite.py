import numpy as np

# find distances between points
def dist(p1, p2):
    return np.linalg.norm(p1 - p2)

# just check the validity of a point on a line segment, to make sure it is within the bounds of the segment
def checkPoint(point, l1, l2):
    minX = np.min([l1[0], l2[0]])
    maxX = np.max([l1[0], l2[0]])
    minY = np.min([l1[1], l2[1]])
    maxY = np.max([l1[1], l2[1]])
    if minX <= point[0] <= maxX and minY <= point[1] <= maxY:
        return point
    return None

# find intersections between segments (with endpoints l1, l2) and a circle (centered on position and with radius = lookAheadDist)
def circleIntersection(currentPos, l1, l2, lookAheadDist):
    segment = l2 - l1
    a = np.dot(segment, segment)
    if a == 0:
        return 0, []

# just do the quadratic formula to find points on the segment a perscribed distance away
    offset = l1 - currentPos
    b = 2 * np.dot(offset, segment)
    c = np.dot(offset, offset) - lookAheadDist**2
    discriminant = b**2 - 4 * a * c
    tolerance = np.finfo(float).eps * max(b**2, abs(4 * a * c), 1.0) * 16
    if discriminant < -tolerance:
        return 0, []

    root = np.sqrt(max(discriminant, 0.0))
    if root <= np.sqrt(tolerance):
        parameters = [-b / (2 * a)]
    else:
        parameters = [(-b - root) / (2 * a), (-b + root) / (2 * a)]

    solutions = []
    for parameter in parameters: # check points - we can get 0, 1, or 2 solutions
        if 0 <= parameter <= 1:
            point = l1 + parameter * segment
            bounded_point = checkPoint(point, l1, l2)
            if bounded_point is not None:
                solutions.append(np.asarray(bounded_point, dtype=float))

    return len(solutions), solutions

# check all segments in the path for possible solutions, choose based on segmentIndex and orientation
def updatePoint(path, currentPos, lookAheadDist, segmentIndex, heading=None):
    if len(path) < 2:
        point = np.asarray(path[0], dtype=float) if len(path) else None
        return point, 0

    # define the segment we are currnetly on based on segmentIndex
    start_index = min(max(int(segmentIndex), 0), len(path) - 2)
    if heading is not None:
        heading_radians = np.radians(heading)
        forward = np.array([np.cos(heading_radians), np.sin(heading_radians)])

    # check every segment in the path, starting at the one that we are currently on
    for i in range(start_index, len(path) - 1):
        numSol, solutions = circleIntersection(
            currentPos, path[i], path[i + 1], lookAheadDist
        )
        if numSol == 0:
            continue

        point = min(solutions, key=lambda candidate: dist(candidate, path[i + 1]))
        if heading is not None and np.dot(point - currentPos, forward) < -1e-9:
            continue
        # we want the solution that is on the earliest possible segment, 
        # but also it needs to be closer to the end of the segment than our currentPos
        if dist(point, path[i + 1]) < dist(currentPos, path[i + 1]):
            return point, i
    #as a fall back, just return the end of tht next segment (or the last point in the path)
    fallback_index = min(start_index + 1, len(path) - 1)
    return np.asarray(path[fallback_index], dtype=float), start_index

# return angle for turning. Positive values mean to turn left
def returnAngleDif(point, heading):
    bearing = np.degrees(np.arctan2(point[1], point[0]))
    return (bearing - heading + 180) % 360 - 180

# this is currently unused (supposed to be for an animation function)
def purePursuitStep(path, currentPos, lookAheadDist, segmentIndex, heading):
    point, index = updatePoint(path, currentPos, lookAheadDist, segmentIndex, heading)
    return point, returnAngleDif(point - currentPos, heading), index

class pathPlanLite:
    def __init__(self, path, home_path, lookAheadDist, heading, mode, resetDist=1.5):
        self.path = np.asarray(path, dtype=float)
        self.home_path = np.asarray(home_path, dtype=float)
        self.active_path = self.path # switch between path and home_path based on mode
        self.lookAheadDist = lookAheadDist
        self.heading = heading
        self.mode = mode
        self.resetDist = resetDist #distance from the final point/following target to stop the car at
        self.segmentIndex = 0
        self.waitingForStart = False #used to reset the car - if it is True, we go to the first point in the path
        self.completed = False #used to stop the car when it is done
        self.defaultMode = mode #used to save the previous mode of the car when we stop the car (setting mode = "stop")
        self.currentPos = None
        self.tagPos = None
        self.selTag = 1 #used to select between multiple tags when on "tab" (there and back) mode
        self.stopNotif = False #used to notify when the car is stopped with a new message
        self.pathSel = 0 #0 means the main path, 1 means the return path for "back" mode
    def reset(self):
        self.segmentIndex = 0 # reset the segment back to the start
        self.waitingForStart = True #this triggers the car to go back to path[0]
        self.completed = False # allows the car to start moving again
        self.mode = self.defaultMode

    # this is run when in "once," "back," or "loop" modes
    def purePursuitStep(self, currentPos, heading=None):
        if (self.mode == "back"):
            self.active_path = self.home_path
        else:
            self.active_path = self.path
        currentPos = np.asarray(currentPos, dtype=float)
        if heading is None:
            heading = self.heading # this allows us to keep past heading if the imu doesn't work
        else:
            self.heading = heading

        if len(self.active_path) == 0:
            return None, 0, self.segmentIndex

        if (not self.waitingForStart
            and self.segmentIndex >= len(self.active_path) - 2
            and dist(currentPos, self.active_path[-1]) <= self.resetDist
        ): # auto resetting for when in loop mode, or stopping when in once mode
            if (self.mode == "loop"):
                self.reset()
            elif (self.mode == "once" or self.mode == "back"):
                self.completed = True

        if self.waitingForStart: # when waitingForStart, go to the initial point until within resetDist, then resume path
            point = self.active_path[0]
            angle = returnAngleDif(point - currentPos, heading)
            if dist(currentPos, point) <= self.resetDist:
                self.waitingForStart = False
                self.segmentIndex = 0
            return point, angle, self.segmentIndex
        # if not waiting for start, then run purePursuit
        point, index = updatePoint(
            self.active_path,
            currentPos,
            self.lookAheadDist,
            self.segmentIndex,
            heading,
        )
        self.segmentIndex = index
        return point, returnAngleDif(point - currentPos, heading), index

    # this is run when in "follow" or "tab" modes
    def followStep(self, currentPos, targetPos, heading = None):
        currentPos = np.asarray(currentPos, dtype=float)
        if heading is None:
            heading = self.heading
        else:
            self.heading = heading

        # if within resetDist and in "tab" mode, switch to the other tag
        # if in "tab" or "follow" mode, and within resetDist, also stop the car
        if (dist(currentPos, targetPos) <= self.resetDist):
            #if (self.mode == "tab" and self.completed == False):
            #   if (self.selTag == 1):
            #        self.selTag = 2
            #    else:
            #        self.selTag = 1
            self.completed = True

        else:
            self.completed = False
        self.waitingForStart = True
        self.segmentIndex = 0
        return targetPos, returnAngleDif(targetPos - currentPos, heading)