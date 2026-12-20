classdef IdentificacionBanco
    % Banco de Simulink para identificar el motor con el cubo inmovilizado.

    properties (Constant)
        DURACION_S = 60         % Incluye varios ciclos del tono mas lento en cada tramo.
        FRACCION_AJUSTE = 0.7   % La parte final queda reservada para simulacion libre.
        SEMILLA = 451          % Repeticion del ruido y las fases sin cambiar el generador global.
        RUIDO_W = 0.05         % rad/s, dispersion supuesta antes de cuantizar.
    end

    methods (Static)
        function T = generar()
            % Una sola planta permite atribuir las diferencias al cruce de velocidad cero.
            raiz = fileparts(fileparts(mfilename('fullpath')));
            mdl = 'motor_banco';
            if bdIsLoaded(mdl)
                error('Banco:Abierto','Cierre motor_banco antes de volver a generarlo.');
            end
            new_system(mdl);
            cierre = onCleanup(@() close_system(mdl, 0));
            IdentificacionBanco.construir(mdl);
            save_system(mdl, fullfile(raiz, 'simulink', [mdl '.slx']));
            ensayos = ["offset", "cruces"];
            resumen = cell(2, 1);
            for k = 1:numel(ensayos)
                nombre = ensayos(k);
                [datos, resumen{k}] = IdentificacionBanco.simular(mdl, nombre);
                writetable(datos, fullfile(raiz, 'datos', "motor_" + nombre + ".csv"));
            end
            T = vertcat(resumen{:});
            writetable(T, fullfile(raiz, 'resultados', 'id_ensayos.csv'));
        end

        function p = preparar(nombre)
            % Excita la zona mecanica con tonos y la electrica con una componente binaria rapida.
            p = Cubo.parametros();
            p.Ts = Cubo.TS;
            t = (0:round(IdentificacionBanco.DURACION_S/p.Ts)-1)'*p.Ts;
            rngLocal = RandStream('mt19937ar','Seed',IdentificacionBanco.SEMILLA);
            p.tonos = [0.31 0.73 1.37 2.43 4.19 7.63 13.97 27.11 51.23 91.73];
            fases = 2*pi*rand(rngLocal, 1, numel(p.tonos));
            pesos = [1 0.8 0.7 0.5 0.4 0.3 0.2 0.16 0.12 0.1]';
            onda = sin(2*pi*t*p.tonos + fases)*pesos;
            onda = onda/max(abs(onda));
            binaria = 2*(rand(rngLocal, size(t)) > 0.5)-1;
            p.ruido = IdentificacionBanco.RUIDO_W*randn(rngLocal, size(t));
            if nombre == "offset"
                % El punto de partida en giro evita el arranque desde el reposo.
                p.w0 = 120;
                p.amplitud = 2.8;
                p.rapida = 1.1;
            else
                % Tension cercana al umbral de Coulomb para revelar el efecto del sentido de giro.
                p.w0 = 0;
                p.amplitud = 0.7;
                p.rapida = 0.12;
            end
            p.i0 = Cubo.friccion(p.w0,p)/p.K_t;
            p.offset = p.R*p.i0 + p.K_t*p.w0;
            p.entrada = [t, p.offset + p.amplitud*onda + p.rapida*binaria];
            p.suave = Cubo.W_SUAVE;
        end

        function [datos, meta] = simular(mdl, nombre)
            % La velocidad real se reserva para medir el SNR y verificar el experimento.
            p = IdentificacionBanco.preparar(nombre);
            in = Simulink.SimulationInput(mdl).setVariable('Banco', p);
            out = sim(in);
            t_s = p.entrada(:,1);
            u_V = p.entrada(:,2);
            w = out.velocidad;
            pico_A = max(abs(out.corriente));
            assert(pico_A < p.I_max_A && max(abs(u_V)) < p.V_max, 'El banco satura el ESCON.');
            assert(all(abs(u_V - p.K_t*w) < p.R*p.I_max_A), 'La orden activa el limitador.');
            w_rad_s = IdentificacionBanco.cuantizar(w + p.ruido);
            datos = table(t_s, u_V, w_rad_s);
            N = height(datos);
            n_ajuste = round(N*IdentificacionBanco.FRACCION_AJUSTE);
            SNR_dB = 20*log10(std(w)/sqrt(mean((w-w_rad_s).^2)));
            cruces = nnz(diff(sign(w(w ~= 0))));
            assert((nombre == "cruces") == (cruces > 0), 'La rueda no respeta el regimen del ensayo.');
            meta = table(nombre,N,p.Ts,p.offset,p.amplitud,p.rapida,min(p.tonos),max(p.tonos), ...
                0.5/p.Ts,SNR_dB,n_ajuste,N-n_ajuste,pico_A,cruces, ...
                'VariableNames',{'ensayo','N','Ts_s','offset_V','multiseno_V','binaria_V', ...
                'f_min_Hz','f_max_Hz','nyquist_Hz','SNR_dB','N_ajuste','N_validacion','pico_A','cruces'});
        end

        function y = cuantizar(w)
            % Usa el incremento de un conteo en el intervalo de medida de la rueda.
            y = round(w/Sensores.PASO_W)*Sensores.PASO_W;
        end

        function construir(mdl)
            % El rotor conserva los dos estados fisicos mientras el soporte elimina el giro del cubo.
            set_param(mdl,'Solver','ode4','FixedStep',num2str(Cubo.TS/Cubo.SUBPASOS), ...
                'StopTime',num2str(IdentificacionBanco.DURACION_S-Cubo.TS), ...
                'ReturnWorkspaceOutputs','on', ...
                'PreLoadFcn','Banco = IdentificacionBanco.preparar("offset");');
            add_block('simulink/Sources/From Workspace',[mdl '/Tension'], ...
                'VariableName','Banco.entrada','SampleTime','Banco.Ts','Interpolate','off', ...
                'OutputAfterFinalValue','Holding final value');
            add_block('simulink/Signal Routing/Mux',[mdl '/Entradas'],'Inputs','2');
            add_block('simulink/Continuous/State-Space',[mdl '/Motor y rueda'], ...
                'A','[0 Banco.K_t/Banco.I_rueda; -Banco.K_t/Banco.L -Banco.R/Banco.L]', ...
                'B','[0 -1/Banco.I_rueda; 1/Banco.L 0]','C','eye(2)','D','zeros(2)', ...
                'X0','[Banco.w0; Banco.i0]');
            add_block('simulink/Signal Routing/Demux',[mdl '/Estados'],'Outputs','2');
            IdentificacionBanco.friccion(mdl);
            for nombre = ["velocidad","corriente"]
                add_block('simulink/Sinks/To Workspace',[mdl '/' char(nombre)], ...
                    'VariableName', char(nombre),'SaveFormat','Array','SampleTime','Banco.Ts');
            end
            lineas = {'Tension/1','Entradas/1'; 'Entradas/1','Motor y rueda/1';
                'Motor y rueda/1','Estados/1'; 'Estados/1','velocidad/1'; 'Estados/2','corriente/1';
                'Estados/1','Escala/1'; 'Escala/1','Signo/1'; 'Signo/1','Coulomb/1';
                'Estados/1','Viscosa/1'; 'Estados/1','Modulo/1'; 'Modulo/1','Producto/1';
                'Estados/1','Producto/2'; 'Producto/1','Arrastre/1'; 'Arrastre/1','Perdidas/3';
                'Coulomb/1','Perdidas/1'; 'Viscosa/1','Perdidas/2'; 'Perdidas/1','Entradas/2'};
            for k = 1:size(lineas,1)
                add_line(mdl,lineas{k,1},lineas{k,2},'autorouting','smart');
            end
            Simulink.BlockDiagram.arrangeSystem(mdl);
            Simulink.Annotation(mdl,'Cubo fijo. El motor vence las perdidas de la rueda.');
        end

        function friccion(mdl)
            % Separa los tres torques para identificar la friccion seca cerca de la inversion.
            ruta = 'simulink/Math Operations/';
            ganancias = {'Escala','1/Banco.suave'; 'Coulomb','Banco.tau_c';
                'Viscosa','Banco.b_w'; 'Arrastre','Banco.c_d'};
            for k = 1:size(ganancias,1)
                add_block([ruta 'Gain'],[mdl '/' ganancias{k,1}],'Gain',ganancias{k,2});
            end
            add_block([ruta 'Trigonometric Function'],[mdl '/Signo'],'Operator','tanh');
            add_block([ruta 'Abs'],[mdl '/Modulo']);
            add_block([ruta 'Product'],[mdl '/Producto']);
            add_block([ruta 'Sum'],[mdl '/Perdidas'],'Inputs','+++');
        end
    end
end
