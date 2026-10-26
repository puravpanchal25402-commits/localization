import numpy as np
from filterpy.kalman import ExtendedKalmanFilter

#constants 
sigma_a = 0.1  #m/s^2 random linear acceleration
sigma_alpha = 1.0  #rad/s^2 random angular acceleration
r_optitrack = np.diag([0.01**2, 0.01**2, 0.02**2])  # sigma_x, sigma_y, sigma_theta
r_encoder = np.array([[0.02**2]])  #  sigma_v
 
# Initial state covariance matrix
p0 = np.diag([0.04**2, 0.04**2, 0.04**2, 0.4**2, 0.4**2])  # x, y, theta, v, w

#sensors rates in HZ
ENC_RATE = 50.0
OPTI_RATE = 120.0

# observation matrices H
h_optitrack = np.array([[1, 0, 0, 0, 0],              #X_position
                        [0, 1, 0, 0, 0],              #Y_position
                        [0, 0, 1, 0, 0]], dtype=float)#heading angle
 # theta is wrapped to [-pi, pi] in the update step

h_encoder = np.array([[0, 0, 0, 1, 0]], dtype=float)  # velocity 

# Angle wrapping function
def wrap(a :float) -> float:
    """Wrap angle to [-pi, pi]."""
    return (a + np.pi) % (2 * np.pi) - np.pi

def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Convert quaternion to yaw angle."""
    return np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy**2 + qz**2))

def motion_model(x: np.ndarray, dt: float) -> np.ndarray:
    """CTRV motion model f: predicts the next state based on the previous state and the time step dt."""
    x_prev, y_prev, theta_prev, v_prev, w_prev = x
    return np.array([
        x_prev + v_prev * np.cos(theta_prev) * dt,   #x_k
        y_prev + v_prev * np.sin(theta_prev) * dt,   #y_k
        wrap(theta_prev + w_prev * dt),              #theta_k
        v_prev,                                      #v_k
        w_prev,                                      #w_k
    ])  

def jacobian_matrix(x: np.ndarray, dt: float) -> np.ndarray:
    """Compute the Jacobian matrix of the motion model."""
    _, _, theta, v, _ = x
    return np.array([
        [1, 0, -v * np.sin(theta) * dt, np.cos(theta) * dt, 0],
        [0, 1,  v * np.cos(theta) * dt, np.sin(theta) * dt, 0],
        [0, 0, 1, 0, dt],
        [0, 0, 0, 1, 0],
        [0, 0, 0, 0, 1]
    ])

def process_noise_covariance(x: np.ndarray, dt: float) -> np.ndarray:
    """Compute the process noise covariance matrix Q."""
    theta = x[2]  
    G = np.array([[0.5 * dt**2 * np.cos(theta), 0],
                  [0.5 * dt**2 * np.sin(theta), 0],
                  [0, 0.5 * dt**2],
                  [dt, 0],
                  [0, dt]])
    return G @ np.diag([sigma_a**2, sigma_alpha**2]) @ G.T


class SwachhBotEKF:
    """Extended Kalman Filter for Swachh Bot Localization and Tracking.

    State vector X = [x, y, theta, v, omega]
    """


    def __init__(self, X0):
        """Create the filter with initial state X0 and initial covariance P0."""
        self.kf = ExtendedKalmanFilter(dim_x=5, dim_z=3)
        self.kf.x = np.asarray(X0, dtype=float).reshape(5, 1)   # X_0
        self.kf.P = p0.copy()                                   # P_0

    # ---------- Prediction step ----------
    def predict(self, dt: float) -> None:
        """X_k^- = f(X_{k-1}),  P_k^- = Phi * P_{k-1} * Phi^T + Q."""
        if dt <= 0:
            return
        X_prev = self.kf.x.flatten()                       # X_{k-1}
        Phi = jacobian_matrix(X_prev, dt)                  # Phi_k
        Q = process_noise_covariance(X_prev, dt)           # Q_k
        self.kf.x = motion_model(X_prev, dt).reshape(-1, 1)   # X_k^-
        self.kf.P = Phi @ self.kf.P @ Phi.T + Q               # P_k^-

    # ---------- Correction step ----------
    def update_optitrack(self, x_meas: float, y_meas: float, yaw_meas: float) -> None:
        """Correction with OptiTrack z = [x, y, theta]."""
        theta_pred = self.kf.x[2, 0]
        yaw_meas = theta_pred + wrap(yaw_meas - theta_pred)   # shift yaw next to prediction
        z = np.array([[x_meas], [y_meas], [yaw_meas]])
        self.kf.update(z,
                       HJacobian=lambda x: h_optitrack,
                       Hx=lambda x: h_optitrack @ x,
                       R=r_optitrack)
        self.kf.x[2, 0] = wrap(self.kf.x[2, 0])

    def update_encoder(self, v_meas: float) -> None:
        """Correction with wheel encoder z = [v]."""
        z = np.array([[v_meas]])
        self.kf.update(z,
                       HJacobian=lambda x: h_encoder,
                       Hx=lambda x: h_encoder @ x,
                       R=r_encoder)

    # ---------- Easy access ----------
    @property
    def X(self) -> np.ndarray:
        """Current state estimate [x, y, theta, v, omega]."""
        return self.kf.x.flatten()

    @property
    def P(self) -> np.ndarray:
        """Current state covariance (5 x 5)."""
        return self.kf.P

def run_filter(measurements):
    """Run the EKF over a list of measurements sorted by time.

    measurements: list of (t, sensor, data)
        sensor = "optitrack": data = (x, y, qx, qy, qz, qw)
        sensor = "encoder":   data = v
    Returns: times, estimated states, variances (diagonal of P)
    """
    ekf = None
    last_t = None
    times, states, variances = [], [], []

    for t, sensor, data in measurements:

        # 1. Start the filter with the first OptiTrack pose (X0)
        if ekf is None:
            if sensor != "optitrack":
                continue                              # wait until OptiTrack sees the robot
            x, y, qx, qy, qz, qw = data
            X0 = [x, y, quat_to_yaw(qx, qy, qz, qw), 0.0, 0.0]
            ekf = SwachhBotEKF(X0)
            last_t = t

        # 2. Every later message: predict to time t, then correct
        else:
            ekf.predict(t - last_t)                   # dt = time since last message
            last_t = t

            if sensor == "optitrack":
                x, y, qx, qy, qz, qw = data
                ekf.update_optitrack(x, y, quat_to_yaw(qx, qy, qz, qw))
            elif sensor == "encoder":
                ekf.update_encoder(data)

        # 3. Save the result of this step
        times.append(t)
        states.append(ekf.X.copy())
        variances.append(np.diag(ekf.P).copy())

    return np.array(times), np.array(states), np.array(variances)
