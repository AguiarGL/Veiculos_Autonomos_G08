%% Visualização dinâmica do LiDAR - ATLASCAR2

%% 1. Importação dos dados e referenciais

importacao_dados;
referenciais;

%% 2. Seleção do tópico LiDAR

lidar = select(bag, ...
    'Topic', '/left_laser/laserscan');

%% 3. Seleção dos varrimentos
%% 3. Seleção dos varrimentos

inicio = 38630;
fim = lidar.NumMessages;
passo = 5;

indices = inicio:passo:fim;
mensagens = readMessages(lidar, indices);
%% 4. Configuração da figura

figure('Name', 'Visualização dinâmica - LiDAR direito');

h = scatter(NaN, NaN, 10, 'b', 'filled');
hold on;

plot(0,0,'ro','MarkerSize',10,'LineWidth',2);
plot(x,y,'go','MarkerSize',10,'LineWidth',2);

axis equal;
grid on;

xlim([-20 20]);
ylim([-20 20]);

xlabel('X (m) - Frente do carro');
ylabel('Y (m) - Esquerda do carro');

legend('Pontos LiDAR','Base link','Sensor');

%% 5. Reprodução dos varrimentos

for k = 1:length(mensagens)

    if ~isgraphics(h)
        break;
    end

    scan = mensagens{k};

    r = double(scan.ranges(:));

    theta = double(scan.angle_min) + ...
        (0:length(r)-1)' * double(scan.angle_increment);

    validos = isfinite(r) & ...
        r >= scan.range_min & ...
        r <= scan.range_max;

    X = r(validos).*cos(theta(validos));
    Y = r(validos).*sin(theta(validos));

    P = [X'; Y'; zeros(1,length(X)); ones(1,length(X))];

    P_carro = T * P;

    set(h,'XData',P_carro(1,:), ...
          'YData',P_carro(2,:));

    title(sprintf('Varrimento %d de %d', ...
        indices(k), lidar.NumMessages));

    drawnow;
    pause(0.1);

end