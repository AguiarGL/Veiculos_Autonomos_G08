%% Correção dos referenciais - LiDAR direito
% Transformação do sensor relativamente ao base_link

%% 1. Posição do LiDAR (m)

x = 1.8575;
y = -0.76;
z = 0.37;

%% 2. Orientação do LiDAR (rad)

roll = 0;
pitch = 0;
yaw = -pi/4;

%% 3. Matriz de rotação

R = eul2rotm([yaw pitch roll], 'ZYX');

%% 4. Matriz de transformação homogénea

T = [R, [x; y; z];
     0, 0, 0, 1];

%% 5. Apresentação da transformação

disp('Transformação do LiDAR direito:');
disp(T);