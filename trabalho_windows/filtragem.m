%% Filtragem dos dados LiDAR - ATLASCAR2

%% 1. Importação dos dados e referenciais

importacao_dados;
referenciais;

lidar = select(bag, ...
    'Topic', '/left_laser/laserscan');

%% 2. Seleção dos varrimentos

inicio = 38630;
fim = lidar.NumMessages;
passo = 5;

indices = inicio:passo:fim;
mensagens = readMessages(lidar, indices);

%% 3. Parâmetros de filtragem

dist_min = 0.10;     % Distância mínima (m)
dist_max = 20;       % Distância máxima (m)
limiar = 0.20;       % Distância entre pontos vizinhos (m)

%% 4. Configuração da figura

figure('Name','Comparação da filtragem');

tiledlayout(1,2);

% Dados originais

nexttile;
h1 = scatter(NaN,NaN,10,'b','filled');
hold on;
plot(0,0,'ro');
plot(x,y,'go');
axis equal;
grid on;
xlim([-20 20]);
ylim([-20 20]);
title('Dados originais');
xlabel('X (m)');
ylabel('Y (m)');

% Dados filtrados

nexttile;
h2 = scatter(NaN,NaN,10,'g','filled');
hold on;
plot(0,0,'ro');
plot(x,y,'go');
axis equal;
grid on;
xlim([-20 20]);
ylim([-20 20]);
title('Dados filtrados');
xlabel('X (m)');
ylabel('Y (m)');

%% 5. Processamento dos varrimentos

for k = 1:length(mensagens)

    if ~isgraphics(h1) || ~isgraphics(h2)
        break;
    end

    scan = mensagens{k};

    r = double(scan.ranges(:));

    theta = double(scan.angle_min) + ...
        (0:length(r)-1)' * double(scan.angle_increment);

    % Coordenadas cartesianas

    X = r.*cos(theta);
    Y = r.*sin(theta);

    % Medições válidas do sensor

    validos = isfinite(r) & ...
        r >= scan.range_min & ...
        r <= scan.range_max;

    % Filtragem por distância

    candidatos = validos & ...
        r >= dist_min & r <= dist_max;

    % Distância entre pontos consecutivos

    d = hypot(diff(X),diff(Y));

    pares = candidatos(1:end-1) & ...
        candidatos(2:end) & d <= limiar;

    anterior = [false; pares];
    seguinte = [pares; false];

    % Remoção de pontos sem vizinhos próximos

    filtrados = candidatos & ...
        (anterior | seguinte);

    %% Transformação para o referencial do carro

    P = [X(validos)'; Y(validos)'; ...
         zeros(1,sum(validos)); ...
         ones(1,sum(validos))];

    P_original = T*P;

    P = [X(filtrados)'; Y(filtrados)'; ...
         zeros(1,sum(filtrados)); ...
         ones(1,sum(filtrados))];

    P_filtrado = T*P;

    %% Atualização dos gráficos

    set(h1,'XData',P_original(1,:), ...
           'YData',P_original(2,:));

    set(h2,'XData',P_filtrado(1,:), ...
           'YData',P_filtrado(2,:));

    sgtitle(sprintf( ...
        'Varrimento %d | Original: %d | Filtrado: %d', ...
        indices(k),sum(validos),sum(filtrados)));

    drawnow;
    pause(0.1);

end