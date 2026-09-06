function f = AttStateFcn(state, in, T)

phi_dot = state(4,:);
theta_dot = state(5,:);
psi_dot = state(6,:);

tau_phi = in(1,:);
tau_theta = in(2,:);
tau_psi = in(3,:);

dphi = in(4,:);
dtheta = in(5,:);
dpsi = in(6,:);

Ixx = 0.01;
Iyy = 0.01;
Izz = 0.0148;
Ir = 2.83e-5;

k = 2.98e-5;
b = 3.23e-7;
l = 0.25;

w1 = sqrt(max(0,(T/(4*k)) - (tau_theta/(2*k*l)) - (tau_psi/(4*b))));

w2 = sqrt(max(0,(T/(4*k)) - (tau_phi /(2*k*l)) + (tau_psi/(4*b))));

w3 = sqrt(max(0,(T/(4*k)) + (tau_theta/(2*k*l)) - (tau_psi/(4*b))));

w4 = sqrt(max(0,(T/(4*k)) + (tau_phi /(2*k*l)) + (tau_psi/(4*b))));

w_alpha = w1 - w2 + w3 - w4;

phi_dot2 = theta_dot*psi_dot*(Iyy - Izz)/Ixx - theta_dot*w_alpha*Ir/Ixx + tau_phi/Ixx + dphi;

theta_dot2 = phi_dot*psi_dot*(Izz - Ixx)/Iyy + phi_dot*w_alpha*Ir/Iyy + tau_theta/Iyy + dtheta;

psi_dot2 = phi_dot*theta_dot*(Ixx - Iyy)/Izz + tau_psi/Izz + dpsi;

f = [phi_dot; theta_dot; psi_dot;
     phi_dot2; theta_dot2; psi_dot2];
end