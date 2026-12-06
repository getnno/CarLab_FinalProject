import numpy as np

# position = np.array([0,0])
# heading = 0
# lookAheadDist = 2.5
# path = np.array([[0,0], [0,5], [5,5], [5,0]])
# segmentIndex = 0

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
        point = np.asarray(path[0], dtype=float) if len(path) else None
        return point, 0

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
            return pt, i # return the point if it is closer to the end of the path than our car is, if not, check the next segment

    return np.asarray(path[min(start_index + 1, len(path) - 1)], dtype=float), start_index # as a fallback, return the endpoint of the next segment or the endpoint of the path if at the end

def returnAngleDif(pt, heading):
    bearing = np.degrees(np.arctan2(pt[1], pt[0]))
    return (bearing - heading + 180) % 360 - 180

def purePursuitStep(path, currentPos, lookAheadDist, segmentIndex, heading):
    pt, i = updatePoint(path, currentPos, lookAheadDist, segmentIndex, heading)
    return pt, returnAngleDif(pt - currentPos, heading), i
