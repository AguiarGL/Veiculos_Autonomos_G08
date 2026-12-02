%% Importação dos dados LiDAR - ATLASCAR2
% Projeto de Veículos Autónomos
% Aquisição em estrada: 30/11/2026

clear;
clc;
close all;

%% 1. Localização dos dados

pasta_projeto = fileparts(mfilename('fullpath'));

pasta_dados = fullfile(pasta_projeto, ...
    'lidar_esquerdo', 'data', ...
    'lidar_esquerdo_20261130_142649');

%% 2. Importação da gravação MCAP

bag = ros2bagreader(pasta_dados);

%% 3. Apresentação dos tópicos disponíveis

disp(bag.AvailableTopics);