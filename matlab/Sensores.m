classdef Sensores
    % Medicion de estado con perturbaciones compartidas entre MATLAB, Simulink y Python.
    properties (Constant)
        PASO_W = 2*pi/(4*2048*Cubo.TS)  % Encoder MILE en cuadratura, docs/fuentes.md.
        PASO_I = 2*Cubo.I_PICO_A/4096   % ADC bipolar supuesto de 12 bits.
    end

    methods (Static)
        function y = medir(x, ruido)
            % Cuantiza despues de sumar los errores, igual que el bloque de muestreo.
            y = x + ruido;
            y(3) = Sensores.PASO_W*round(y(3)/Sensores.PASO_W);
            y(4) = Sensores.PASO_I*round(y(4)/Sensores.PASO_I);
        end
    end
end
