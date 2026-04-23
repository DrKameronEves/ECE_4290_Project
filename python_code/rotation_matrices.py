import numpy as np

def i2m_rotation_matrix():

    # HW1 SECTION START ------------------------------------------
    # Generate the passive positive right handed rotation matrix 
    # from the inertial frame to the reference frame that matplotlib
    # uses for 3D plotting (north-west-up).

    # - GIVEN -

    # Nothing. You do not need any given variables to create this.

    # - WORK - 

    Ri2m = np.array([[ 1,  0,  0],
                     [ 0, -1,  0],
                     [ 0,  0, -1]])
    
    # - FIND -

    # Ri2m   # 3 by 3 numpy array - Rotation matrix from inertial frame to matlab's plotting reference frame

    # HW1 SECTION END --------------------------------------------

    return Ri2m

def i2b_rotation_matrix(phi: float, theta: float, psi: float):

    # HW1 SECTION START ------------------------------------------
    # Generate the passive positive right handed rotation matrix 
    # from the inertial frame to the body frame.

    # - GIVEN -

    phi   # float - Roll attitude angle in radians
    theta # float - Pitch attitude angle in radians
    psi   # float - Yaw attitude angle in radians

    # - WORK - 

    Rz = np.array([[np.cos(psi),  np.sin(psi),  0],
                   [-np.sin(psi), np.cos(psi),  0],
                   [0,            0,            1]])
    Ry = np.array([[np.cos(theta),  0, -np.sin(theta)],
                   [0,              1,  0],
                   [np.sin(theta),  0,  np.cos(theta)]])
    Rx = np.array([[1, 0,           0],
                   [0, np.cos(phi), np.sin(phi)],
                   [0, -np.sin(phi), np.cos(phi)]])
    Ri2b = Rx @ Ry @ Rz
    
    # - FIND -

    # Ri2b   # 3 by 3 numpy array - Rotation matrix from inertial frame to body frame

    # HW1 SECTION END --------------------------------------------

    return Ri2b

def b2w_rotation_matrix(alpha: float, beta: float):
    
    # HW3 SECTION START ------------------------------------------
    # Generate the passive positive right handed rotation matrix
    # from the body frame to the wind frame.

    # - GIVEN -

    alpha # float - rad - Angle of attack
    beta  # float - rad - Sideslip angle

    # - WORK -

    # Rotation about y-axis (pitch) by -alpha
    Rb2s = np.array([[np.cos(-alpha), 0, -np.sin(-alpha)],
                     [             0, 1,               0],
                     [np.sin(-alpha), 0,  np.cos(-alpha)]])

    # Rotation about z-axis (yaw) by beta
    Rs2w = np.array([[ np.cos(beta), np.sin(beta), 0],
                     [-np.sin(beta), np.cos(beta), 0],
                     [            0,            0, 1]])

    # Combined rotation
    Rb2w = Rs2w @ Rb2s

    # - FIND -

    # Rb2w # 3x3 numpy array - Rotation matrix from body frame to wind frame

    # HW3 SECTION END -------------------------------------------

    return Rb2w