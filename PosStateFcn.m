function f = PosStateFcn(state, in)

x_dot = state(4,:);
y_dot = state(5,:);
z_dot = state(6,:);

ux = in(1,:);
uy = in(2,:);
uz = in(3,:);

dx = in(4,:);
dy = in(5,:);
dz = in(6,:);

m = 1.121;

Ax = 5.56e-4;
Ay = 5.56e-4;
Az = 6.35e-4;

x_dot2 = ux - (Ax/m)*x_dot + dx;

y_dot2 = uy - (Ay/m)*y_dot + dy;

z_dot2 = uz - (Az/m)*z_dot + dz;

f = [x_dot; y_dot; z_dot
     x_dot2; y_dot2; z_dot2];
end