classdef Identificacion
    % Estimacion y validacion del motor en MATLAB con registros de Simulink.

    properties (Constant)
        VECINDAD_RAD_S = 1       % Ventana local en torno a la inversion, unas tres cuentas del encoder.
        RETARDOS = 20            % Correlaciones de innovaciones dentro de los primeros 40 ms.
    end

    methods (Static)
        function ejecutar()
            % Regenera las muestras antes de separar el ajuste y la prueba temporal.
            disp(IdentificacionBanco.generar());
            Identificacion.analizar();
        end

        function analizar()
            % Repite los ajustes sobre los CSV sin necesidad de volver a simular el banco.
            raiz = fileparts(fileparts(mfilename('fullpath')));
            res = fullfile(raiz, 'resultados');
            nombres = ["offset", "cruces"];
            ensayos = cell(2,1);
            for k = 1:2
                ruta = fullfile(raiz, 'datos', "motor_" + nombres(k) + ".csv");
                ensayos{k} = Identificacion.leer(ruta, nombres(k));
            end
            Identificacion.figuraDatos(ensayos, res);
            IdentificacionAjuste.cajaGris(ensayos, res);
            IdentificacionAjuste.narx(ensayos{2}, res);
            ajustes = cell(2,1);
            residuos = cell(2,1);
            for k = 1:2
                [ajustes{k}, residuos{k}, mejor] = Identificacion.lineales(ensayos{k});
                if k == 1
                    Identificacion.bodeFisico(mejor, ensayos{k}, res);
                end
            end
            T = vertcat(ajustes{:});
            writetable(T, fullfile(res, 'id_lineales.csv'));
            writetable(vertcat(residuos{:}), fullfile(res,'id_residuos.csv'));
            disp(T);
        end

        function d = leer(ruta, nombre)
            % Rechaza muestras perdidas o fuera de orden antes de construir iddata.
            if ~isfile(ruta)
                error('Banco:Falta','Falta %s. Ejecute IdentificacionBanco.generar().', ruta);
            end
            datos = readtable(ruta);
            columnas = {'t_s','u_V','w_rad_s'};
            N = round(IdentificacionBanco.DURACION_S/Cubo.TS);
            if ~isequal(datos.Properties.VariableNames, columnas) || height(datos) ~= N || ...
                    ~all(varfun(@isnumeric,datos,'OutputFormat','uniform')) || ...
                    any(~isfinite(datos{:,:}),'all') || any(abs(datos.t_s-(0:N-1)'*Cubo.TS)>1e-9)
                error('Banco:Datos','Columnas o tiempos invalidos en %s. Regenere los datos.',ruta);
            end
            n = round(N*IdentificacionBanco.FRACCION_AJUSTE);
            d.nombre = string(nombre);
            d.t = datos.t_s;
            d.u = datos.u_V;
            d.y = datos.w_rad_s;
            d.ajuste = 1:n;
            d.prueba = n+1:N;
            d.mediaU = mean(d.u(d.ajuste));
            d.mediaY = mean(d.y(d.ajuste));
            d.z = iddata(d.y-d.mediaY,d.u-d.mediaU,Cubo.TS);
        end

        function [tabla, residuos, ganador] = lineales(d)
            % El barrido conserva un retardo de entrada por la causalidad del muestreo.
            z = d.z(d.ajuste);
            modelos = cell(7,1);
            nombres = strings(7,1);
            for k = 1:4
                modelos{k} = arx(z,[k k 1]);
                nombres(k) = "ARX_" + k + "_" + k + "_1";
            end
            opt = armaxOptions('EnforceStability',true,'Display','off');
            opt.SearchOptions.MaxIterations = 12;
            modelos{5} = armax(z,[2 2 2 1],opt);
            modelos{6} = oe(z,[2 2 1]);
            modelos{7} = tfest(z,2,1,'Ts',Cubo.TS);
            nombres(5:7) = ["ARMAX_2_2_2_1"; "OE_2_2_1"; "tfest_2_1"];
            filas = cell(size(modelos));
            rastros = cell(size(modelos));
            for k = 1:numel(modelos)
                [filas{k}, rastros{k}] = Identificacion.evaluar(d, modelos{k}, nombres(k));
            end
            tabla = vertcat(filas{:});
            residuos = vertcat(rastros{:});
            [~,indice] = max(tabla.NRMSE_pct);
            ganador = modelos{indice};
        end

        function [fila, rastro] = evaluar(d, m, estructura)
            % La simulacion libre usa la entrada completa para llegar al corte sin reiniciar estados.
            yhat = lsim(tf(m), d.u-d.mediaU,d.t) + d.mediaY;
            [ajuste, rmse, local] = Identificacion.puntuar(d, yhat);
            innovacion = pe(m,d.z,1);
            e = innovacion.OutputData;
            rastro = Identificacion.correlaciones(e(d.prueba), d.u(d.prueba));
            rastro.ensayo = repmat(d.nombre, height(rastro), 1);
            rastro.modelo = repmat(estructura, height(rastro), 1);
            fuera = nnz(abs(rastro.auto)>rastro.banda95 | abs(rastro.cruzada)>rastro.banda95);
            fila = table(d.nombre,estructura,ajuste,rmse,local,fpe(m),aic(m,'AIC'),fuera, ...
                'VariableNames',{'ensayo','modelo','NRMSE_pct','RMSE_rad_s','RMSE_cero_rad_s', ...
                'FPE','AIC','retardos_fuera_95'});
        end

        function [ajuste, rmse, local] = puntuar(d, yhat)
            % Mide el error libre sobre el ultimo tramo y aisla la zona de friccion seca.
            y = d.y(d.prueba);
            e = y - yhat(d.prueba);
            ajuste = 100*(1 - norm(e)/norm(y - mean(y)));
            rmse = sqrt(mean(e.^2));
            local = sqrt(mean(e(abs(y) <= Identificacion.VECINDAD_RAD_S).^2));
        end

        function T = correlaciones(e,u)
            % Busca memoria residual y dependencia de entradas pasadas con bandas simultaneas.
            e = e-mean(e);
            u = u-mean(u);
            retardo = (1:Identificacion.RETARDOS)';
            auto = zeros(size(retardo));
            cruzada = auto;
            for k = retardo'
                auto(k) = e(k+1:end)'*e(1:end-k)/(e'*e);
                cruzada(k) = e(k+1:end)'*u(1:end-k)/(norm(e)*norm(u));
            end
            % Bonferroni para las dos familias de retardos de cada modelo.
            banda95 = sqrt(2)*erfcinv(0.05/(2*numel(retardo)))./sqrt(numel(e)-retardo);
            T = table(retardo,auto,cruzada,banda95);
        end

        function figuraDatos(ensayos, res)
            % Muestra el mismo intervalo de cada ensayo para distinguir los cambios de signo.
            f = figure('Visible','off','Position',[0 0 1050 530]);
            cierre = onCleanup(@() close(f));
            theme(f,'light');
            tiledlayout(2,2);
            for k = 1:2
                d = ensayos{k};
                tramo = d.t < 6;
                nexttile(k);
                plot(d.t(tramo),d.u(tramo),'Color',[0.08 0.30 0.51]);
                ylabel('Voltaje [V]'); title(d.nombre); grid on;
                nexttile(k+2);
                plot(d.t(tramo),d.y(tramo),'Color',[0.78 0.35 0.08]);
                ylabel('Velocidad [rad/s]'); xlabel('Tiempo [s]'); grid on;
            end
            exportgraphics(f,fullfile(res,'id_entradas.png'),'Resolution',160);
        end

        function bodeFisico(m, d, res)
            % Contrasta el mejor ajuste en giro positivo con el motor muestreado a la misma tasa.
            p = Cubo.parametros();
            b = p.b_w + 2*p.c_d*abs(d.mediaY);
            A = [-b/p.I_rueda p.K_t/p.I_rueda; -p.K_t/p.L -p.R/p.L];
            fisico = c2d(ss(A,[0;1/p.L],[1 0],0),Cubo.TS,'zoh');
            Hz = logspace(-1,log10(0.45/Cubo.TS),300)';
            H = [squeeze(freqresp(fisico,2*pi*Hz)),squeeze(freqresp(tf(m),2*pi*Hz))];
            db = 20*log10(abs(H));
            fase = unwrap(angle(H))*180/pi;
            T = table(Hz,db(:,1),db(:,2),fase(:,1),fase(:,2),'VariableNames', ...
                {'Hz','fisico_dB','ajuste_dB','fisico_deg','ajuste_deg'});
            writetable(T,fullfile(res,'id_bode.csv'));
            f = figure('Visible','off','Position',[0 0 760 570]);
            cierre = onCleanup(@() close(f));
            theme(f,'light');
            tiledlayout(2,1);
            nexttile; semilogx(Hz,db(:,1),'-',Hz,db(:,2),'--','LineWidth',1.5);
            ylabel('Magnitud [dB]'); legend('Modelo físico','Identificación'); grid on;
            nexttile; semilogx(Hz,fase(:,1),'-',Hz,fase(:,2),'--','LineWidth',1.5);
            xlabel('Frecuencia [Hz]'); ylabel('Fase [°]'); grid on;
            exportgraphics(f,fullfile(res,'id_bode.png'),'Resolution',160);
        end
    end
end
