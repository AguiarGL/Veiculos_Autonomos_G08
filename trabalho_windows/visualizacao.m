%% Visualização dos dados LiDAR

%% 1. Importar os dados e os referenciais

importacao_dados;
referenciais;

%% 2. Selecionar o tópico LiDAR

lidar = select(bag, ...
    'Topic', '/left_laser/laserscan');

%% 3. Ler um varrimento

mensagens = readMessages(lidar, 1000);
scan = mensagens{1};

%% 4. Converter coordenadas polares em cartesianas

r = double(scan.ranges(:));

theta = double(scan.angle_min) + ...
    (0:length(r)-1)' * double(scan.angle_increment);

validos = isfinite(r) & ...
    r >= scan.range_min & ...
    r <= scan.range_max;

X = r(validos).*cos(theta(validos));
Y = r(validos).*sin(theta(validos));

%% 5. Transformar para o referencial do carro

P = [X'; Y'; zeros(1,length(X)); ones(1,length(X))];

P_carro = T * P;

%% 6. Representação gráfica

figure('Name','LiDAR direito');

scatter(P_carro(1,:), P_carro(2,:), 10, 'b', 'filled');
hold on;

plot(0,0,'ro','MarkerSize',10,'LineWidth',2);
plot(x,y,'go','MarkerSize',10,'LineWidth',2);

axis equal;
grid on;

xlabel('X (m) - Frente do carro');
ylabel('Y (m) - Esquerda do carro');

title('Varrimento LiDAR no referencial base_link');

legend('Pontos LiDAR','Base link','Sensor');