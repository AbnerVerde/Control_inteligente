clc
clear UART_arduino

% Abrir puerto
UART_arduino = serialport("COM7",9600);
configureTerminator(UART_arduino,"LF");
flush(UART_arduino);

% -------- NUEVO: Setpoint definido desde MATLAB --------
consigna = 200;        % <--- Aquí colocas el SETPOINT

% Variables internas
error_pasado = 0;

% -------- NUEVO: Variables para registro de datos --------
tiempo_max = 90;              % 90 segundos
t0 = tic;                     % iniciar temporizador
Kpg = [];        % almacenar Kp
Kig = [];        % almacenar Ki
Kdg = [];        % almacenar Kd
tiempos = [];                 % almacenar tiempo relativo

while true

    % Salir después de 90 segundos
    if toc(t0) >= tiempo_max
        break;
    end

    % ----------------------------------------------------
    % 1) RECIBIR DE ARDUINO → "error_actual,error_pasado"
    % ----------------------------------------------------
    linea = readline(UART_arduino);
    disp("Dato recibido: " + linea);

    datos = split(linea, ",");
    
    if numel(datos) < 2
        disp("Dato inválido, ignorado.");
        continue;
    end

    error_actual = str2double(datos{1});
    error_pasado = str2double(datos{2});

    tiempos(end+1) = toc(t0);

    % ----------------------------------------------------
    % 2) EVALUAR EL CONTROL DIFUSO FIS:
    % ----------------------------------------------------
    salida = evalfis(PID, [error_actual error_pasado]);

    Kp = salida(1);
    Ki = salida(2);
    Kd = salida(3);

    % Guardar datos
    Kpg(end+1) = Kp;
    Kig(end+1) = Ki;
    Kdg(end+1) = Kd;
    
    % Mostrar valores
    fprintf("Kp = %.6f   Ki = %.6f   Kd = %.6f   Consigna = %.2f\n", ...
        Kp, Ki, Kd, consigna);

    % ----------------------------------------------------
    % 3) ENVIAR A ARDUINO → "Kp,Ki,Kd,consigna"
    % ----------------------------------------------------
    msg = sprintf('%.6f,%.6f,%.6f,%.2f', Kp, Ki, Kd, consigna);
    writeline(UART_arduino, msg);

end


% ---------------------------------------------------------
% -------- GRAFICAR DESPUÉS DE 90 SEGUNDOS ----------------
% ---------------------------------------------------------

figure;

% Subplot para Kp
subplot(3,1,1);
plot(tiempos, Kpg, 'red', 'LineWidth', 0.5);
ylabel('K_p', 'FontSize', 11);
title('Proporcional (K_p)', 'FontSize', 10);
grid on;
xlim([min(tiempos) max(tiempos)]);

% Subplot para Ki
subplot(3,1,2);
plot(tiempos, Kig, 'blue', 'LineWidth', 0.5);
ylabel('K_i', 'FontSize', 11);
title('Integral (K_i)', 'FontSize', 10);
grid on;
xlim([min(tiempos) max(tiempos)]);

% Subplot para Kd
subplot(3,1,3);
plot(tiempos, Kdg, 'green', 'LineWidth', 0.5);
xlabel('Tiempo (s)', 'FontSize', 11);
ylabel('K_d', 'FontSize', 11);
title('Derivativo (K_d)', 'FontSize', 10);
grid on;
