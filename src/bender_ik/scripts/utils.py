#!/usr/bin/env python3
import numpy as np
from fk_solution import fk_solution
import tf_transformations as tf

def wrap_to_pi(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


class bender_solution():
    def __init__(self):
        self.position = None
        self.orientation = None
        self.joints = None
        self._jacobian, self._fk = fk_solution()
        
    
    def update(self, joints):
        self.joints = joints

        fk = self._fk(*self.joints)  # matriz 4x4 de transformación homogénea

        self.position = fk[:3, 3]
        self.orientation = tf.quaternion_from_matrix(fk)  # [x, y, z, w]
        self.euler = tf.euler_from_matrix(fk[:3, :3])     # (roll, pitch, yaw)

    def get_pose(self):
        return self.position,self.orientation

    def compute_ik(self, desired_position, desired_orientation_rpy, max_iters=500, epsilon=1e-3, max_attempts=5):
        q = np.array(self.joints, dtype=float)  
        for attempt in range(max_attempts):
            

            for i in range(max_iters):
                T = self._fk(*q)
                pos = T[:3, 3]
                R = T[:3, :3]

                current_rpy = np.array([
                    np.arctan2(R[2,1], R[2,2]),
                    -np.arcsin(R[2,0]),
                    np.arctan2(R[1,0], R[0,0])
                ])

                pos_error = desired_position - pos
                ori_error = (desired_orientation_rpy - current_rpy + np.pi) % (2 * np.pi) - np.pi
                error = np.concatenate((pos_error, ori_error))
                
                if np.linalg.norm(error) < epsilon:
                    return q
                
                J = self._jacobian(*q)
                delta_q = np.linalg.pinv(J) @ error
                q += delta_q
                q = wrap_to_pi(q)

            print(f"Intento {attempt+1}/{max_attempts} falló.")
            q = np.random.uniform(-np.pi, np.pi, size=6) 

        print("No se encontró solución después de múltiples intentos.")
        return None
