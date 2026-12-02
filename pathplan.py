import numpy as np

position = np.array([0,0])
heading = 0
lookAheadDist = 50
path = np.array([[0,0], [0,10], [10,10], [10,0]])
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
    l1_norm = l1 - currentPos
    l2_norm = l2 - currentPos

    line = l2 - l1
    dx = line[0]
    dy = line[1]
    dr = np.linalg.norm(l1 - l2)
    det = np.linalg.det([l1_norm, l2_norm])
    numSol = 0
    sol = np.array([])
    descriminant = np.power(lookAheadDist, 2) * np.power(dr, 2) - np.power(det, 2)
    if (descriminant > 0):
        solx1 = (det * dy + np.sign(dy) * dx * np.sqrt(descriminant))/np.power(dr, 2)
        soly1 = (-det * dx + np.abs(dy) * np.sqrt(descriminant))/np.power(dr, 2)
        solx2 = (det * dy - np.sign(dy) * dx * np.sqrt(descriminant))/np.power(dr, 2)
        soly2 = (-det * dx - np.abs(dy) * np.sqrt(descriminant))/np.power(dr, 2)

        p1 = checkPoint([solx1, soly1], l1_norm, l2_norm)
        p2= checkPoint([solx2, soly2], l1_norm, l2_norm)
        if (p1 is not None):
            sol = np.append(sol, p1)
            numSol += 1
        if (p2 is not None):
            sol = np.append(sol, p2)
            numSol += 1
    elif (descriminant == 0):
        solx1 = (det * dy)/np.power(dr, 2)
        soly1 = (-det * dx)/np.power(dr, 2)
        p1 = checkPoint([solx1, soly1], l1_norm, l2_norm)
        if (p1 is not None):
            sol = np.append(sol, p1)    
            numSol += 1
    else:
        numSol = 0
        sol = None
    return numSol, sol

def step(path, currentPos, heading, lookAheadDist, segmentIndex):
    for i in range(segmentIndex , len(i)-1):
        numSol, sol = circleIntersection(currentPos, path[i], path[i+1], lookAheadDist)
        if (numSol == 0):
            return None
        elif (numSol == 1):
            pt = sol
        elif (numSol == 2):
            dist0 = dist(sol[0], path[i+1])
            dist1 = dist(sol[1], path[i+1])
            if (dist0 < dist1):
                pt = sol[0]
            else:
                pt = sol[1]
        if (dist(pt, path[i+1]) < dist(currentPos, path[i+1])):
            break
        else:
            segmentIndex += 1
            continue
    return pt
# print(dist(np.array([2, 2]), np.array([5, 6])))