clc
clear UART_arduino

UART_arduino = serialport("COM7",9600);
configureTerminator(UART_arduino,"LF");
flush(UART_arduino);

dato_entrada2 = 0;      % error previo
th_des = 400;           % <<< --- SETPOINT DEFINIDO EN MATLAB

while true
    try
        linea = readline(UART_arduino);
        th = str2double(linea);

        if isnan(th)
            continue
        end

        % ---- CONTROL ----
        error = th_des - th;
        output = evalfis(fuzzy_1_clasico, [error dato_entrada2]);
        dato_entrada2 = error;

        % ---- SATURACION ----
        pwm = round(max(min(output,255),0));

        % ---- ENVIAR PWM ----
        writeline(UART_arduino, num2str(pwm));

        pause(0.01);

    catch
        break
    end
end
