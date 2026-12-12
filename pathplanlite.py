import numpy as np


def dist(p1, p2):
    return np.linalg.norm(p1 - p2)


def checkPoint(point, l1, l2):
    minX = np.min([l1[0], l2[0]])
    maxX = np.max([l1[0], l2[0]])
    minY = np.min([l1[1], l2[1]])
    maxY = np.max([l1[1], l2[1]])
    if minX <= point[0] <= maxX and minY <= point[1] <= maxY:
        return point
    return None


def circleIntersection(currentPos, l1, l2, lookAheadDist):
    segment = l2 - l1
    a = np.dot(segment, segment)
    if a == 0:
        return 0, []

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
    for parameter in parameters:
        if 0 <= parameter <= 1:
            point = l1 + parameter * segment
            bounded_point = checkPoint(point, l1, l2)
            if bounded_point is not None:
                solutions.append(np.asarray(bounded_point, dtype=float))

    return len(solutions), solutions


def updatePoint(path, currentPos, lookAheadDist, segmentIndex, heading=None):
    if len(path) < 2:
        point = np.asarray(path[0], dtype=float) if len(path) else None
        return point, 0

    start_index = min(max(int(segmentIndex), 0), len(path) - 2)
    if heading is not None:
        heading_radians = np.radians(heading)
        forward = np.array([np.cos(heading_radians), np.sin(heading_radians)])

    for i in range(start_index, len(path) - 1):
        numSol, solutions = circleIntersection(
            currentPos, path[i], path[i + 1], lookAheadDist
        )
        if numSol == 0:
            continue

        point = min(solutions, key=lambda candidate: dist(candidate, path[i + 1]))
        if heading is not None and np.dot(point - currentPos, forward) < -1e-9:
            continue
        if dist(point, path[i + 1]) < dist(currentPos, path[i + 1]):
            return point, i

    fallback_index = min(start_index + 1, len(path) - 1)
    return np.asarray(path[fallback_index], dtype=float), start_index


def returnAngleDif(point, heading):
    bearing = np.degrees(np.arctan2(point[1], point[0]))
    return (bearing - heading + 180) % 360 - 180


def purePursuitStep(path, currentPos, lookAheadDist, segmentIndex, heading):
    point, index = updatePoint(path, currentPos, lookAheadDist, segmentIndex, heading)
    return point, returnAngleDif(point - currentPos, heading), index

class pathPlanLite:
    def __init__(self, path, lookAheadDist, heading, mode, resetDist=1.5):
        self.path = np.asarray(path, dtype=float)
        self.lookAheadDist = lookAheadDist
        self.heading = heading
        self.mode = mode
        self.resetDist = resetDist
        self.segmentIndex = 0
        self.waitingForStart = False
        self.completed = False
        self.defaultMode = mode
        self.currentPos = None
        self.tagPos = None
        self.selTag = 1

    def reset(self):
        self.segmentIndex = 0
        self.waitingForStart = True
        self.completed = False
        self.mode = self.defaultMode

    def purePursuitStep(self, currentPos, heading=None):
        currentPos = np.asarray(currentPos, dtype=float)
        if heading is None:
            heading = self.heading
        else:
            self.heading = heading

        if len(self.path) == 0:
            return None, 0, self.segmentIndex

        if (not self.waitingForStart
            and self.segmentIndex >= len(self.path) - 2
            and dist(currentPos, self.path[-1]) <= self.resetDist
        ):
            if (self.mode == "loop"):
                self.reset()
            elif (self.mode == "once"):
                self.completed = True

        if self.waitingForStart:
            point = self.path[0]
            angle = returnAngleDif(point - currentPos, heading)
            if dist(currentPos, point) <= self.resetDist:
                self.waitingForStart = False
                self.segmentIndex = 0
            return point, angle, self.segmentIndex

        point, index = updatePoint(
            self.path,
            currentPos,
            self.lookAheadDist,
            self.segmentIndex,
            heading,
        )
        self.segmentIndex = index
        return point, returnAngleDif(point - currentPos, heading), index
    def followStep(self, currentPos, targetPos, heading = None):
        currentPos = np.asarray(currentPos, dtype=float)
        if heading is None:
            heading = self.heading
        else:
            self.heading = heading

        if (dist(currentPos, targetPos) <= self.resetDist):
            if (self.mode == "tab" and self.completed == False):
                if (self.selTag == 1):
                    self.selTag = 2
                else:
                    self.selTag = 1
            self.completed = True

        else:
            self.completed = False
        self.waitingForStart = True
        self.segmentIndex = 0
        return targetPos, returnAngleDif(targetPos - currentPos, heading)