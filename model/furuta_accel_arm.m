function a = furuta_accel_arm(m, x, u)
%FURUTA_ACCEL_ARM theta1'' produced by the virtual torque u at state x (Eq. 11 of the paper).
%   This is what the firmware sends to the stepper motor.
dx = furuta_ode(m, x, u);
a = dx(3);
end
