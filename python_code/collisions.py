import numpy as np


def line_crosses_plane(p1, p2, ABCD):
    # Check if a line intersects a surface
    # m*z+b=ABC*[x;y]+B
    # b-B=[ABC,-m]*[x;y;z]
    # Intersection exists if rank([ABC,-m]) == 3
    # [x;y;z] = [ABC,-m]^-1*(b-B)

    # Vector and base point definition of a line.
    m = p2 - p1
    b = p1

    # Two vector and base point definition of a plane (i.e. the
    # wall) We also append on the vector of the line so that we
    # have a 3x3 matrix.
    M = np.column_stack((ABCD[:, [2]] - ABCD[:, [0]], ABCD[:, [1]] - ABCD[:, [0]], -m))
    B = ABCD[:, [0]]

    # If M is invertable then the two vectors forming the plane
    # (defined to be linerarly independant) must be linearly
    # independant with the vector forming the line. This implies
    # that there exists a point where the line intersects the
    # plane. We find that point by inverting the matrix (see the
    # math above).
    if np.linalg.matrix_rank(M) == 3:
        # Coeficents for the vectors defining the plane and line
        # at the intersection.
        xyz = np.linalg.solve(M, b - B)

        # We could also find the intersection point with M(:,1:2)*xyz(1:2)
        # + B.
        intersection = m * xyz[2, 0] + b

        # Confirm that the intersection occurs between the start
        # and end of the path.
        between_lines = (0 <= xyz[2, 0]) and (xyz[2, 0] <= 1)
    else:
        # If M is not invertable then the plane and the lines are
        # parallel.
        intersection = np.full((3, 1), np.inf)
        between_lines = np.nan

    return intersection, between_lines


def point_in_face(intersection, ABCD):
    # Check if a point on a plane is in a rectangle

    # ABC and CDA angles with vectors pointing away from points B
    # and D respectively
    ABC = np.column_stack((ABCD[:, [0]] - ABCD[:, [1]], ABCD[:, [2]] - ABCD[:, [1]]))
    CDA = np.column_stack((ABCD[:, [2]] - ABCD[:, [3]], ABCD[:, [0]] - ABCD[:, [3]]))

    # Find a linear combination of the two angle vectors that
    # produces a vector from the points B and D to the intersection
    IB = np.linalg.solve(ABC.T @ ABC, ABC.T @ (intersection - ABCD[:, [1]]))
    ID = np.linalg.solve(CDA.T @ CDA, CDA.T @ (intersection - ABCD[:, [3]]))

    # If these coefficents are all positive then the point is in
    # the given rectangle.
    point_is_in_face = np.all(IB >= 0) and np.all(ID >= 0)

    return point_is_in_face


def line_crosses_box(x_limits, y_limits, z_limits, r, q):
    # Calculate where an infinite line intersects an axis-aligned box.
    # Line parameterization used here is p(alpha) = r + alpha*q.

    # Box limits in each coordinate direction.
    limits = np.array([x_limits, y_limits, z_limits], dtype=float)
    lower = np.minimum(limits[:, 0], limits[:, 1])
    upper = np.maximum(limits[:, 0], limits[:, 1])

    # 3x1 vectors for the line base point and direction.
    r = np.asarray(r, dtype=float).reshape(3, 1)
    q = np.asarray(q, dtype=float).reshape(3, 1)

    tol = 1e-12

    # Candidate alphas come from each plane x=min/max, y=min/max, z=min/max
    # where the line is not parallel to that plane normal.
    nonzero = np.abs(q[:, 0]) > tol
    if not np.any(nonzero):
        return np.empty((3, 0))

    axis_idx = np.where(nonzero)[0]
    alpha_low = (lower[axis_idx] - r[axis_idx, 0]) / q[axis_idx, 0]
    alpha_high = (upper[axis_idx] - r[axis_idx, 0]) / q[axis_idx, 0]
    alpha_candidates = np.concatenate((alpha_low, alpha_high))

    # Evaluate all candidates at once and keep only points that lie on box faces.
    points = r + q @ alpha_candidates.reshape(1, -1)
    in_box = np.all((points >= (lower.reshape(3, 1) - tol)) & (points <= (upper.reshape(3, 1) + tol)), axis=0)

    points = points[:, in_box]
    alpha = alpha_candidates[in_box]

    if points.shape[1] == 0:
        return np.empty((3, 0))

    # Sort intersections along the line parameter and remove duplicates
    # (edge/corner hits can be produced by multiple faces).
    order = np.argsort(alpha)
    points = points[:, order]

    unique_points = [points[:, [0]]]
    for i in range(1, points.shape[1]):
        if not np.allclose(points[:, [i]], unique_points[-1], atol=tol, rtol=0.0):
            unique_points.append(points[:, [i]])

    intersections = np.hstack(unique_points)

    return intersections

