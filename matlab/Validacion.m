classdef Validacion
    % Compara resultados independientes con entradas identicas y limites comunes.
    properties (Constant)
        % Con friccion completa los lazos tienen un polo inestable en reposo: el redondeo
        % crece unas diez veces cada 2 s y en E3 con LQI llega a 1e-6 cerca de los 14 s.
        % A 10 s sigue bajo 1e-6 e incluye la caida del PID con sesgo (4,4 s).
        HORIZONTE_S = 10
        TOLERANCIA = 1e-6  % Grados, rpm, A y V: solo admite diferencias de redondeo.
    end

    methods (Static)
        function c = casos()
            % Cada fila identifica un ensayo reproducible de python/entrega.py.
            filas = {'a1_pid' false 1 5 3 true 0 0};
            nombres = {'pid','lqr','rueda','lqi'};
            for k = 1:numel(nombres)
                filas = [filas; {['E1_' nombres{k}] true k 5 3 false 0 0;
                                 ['E2_' nombres{k}] true k 5 3 true 0 0;
                                 ['E3_' nombres{k}] true k 0 20 false 1 0}]; %#ok<AGROW>
            end
            filas = [filas; {'E8_1_lqi' true 4 5 3 false 0 1; 'E8_2_lqi' true 4 5 3 false 0 2}];
            c = cell2struct(filas, ...
                {'nombre','completo','ctrl','theta0','t_final','golpe','sesgo','retardo'}, 2);
        end

        function [t, X, U] = simularCaso(cs, P, fuente, mdl)
            % Mantiene las mismas condiciones iniciales y perturbaciones en ambos simuladores.
            if strcmp(fuente, 'simulink')
                in = Simulink.SimulationInput(mdl).setVariable('P', P);
                in = in.setModelParameter('StopTime', num2str(cs.t_final));
                out = sim(in);
                X = out.x_sim; U = out.u_sim; t = (0:size(X, 1) - 1)'*P.Ts;
                return
            end
            reguladores = {Cubo.pidPolos(P), struct('tipo','lqr','K',P.K), ...
                           Cubo.pidRueda(P), struct('tipo','lqi','K',P.K_lqi)};
            c = reguladores{P.controlador};
            errores = [];
            if P.sensores, errores = P.errores(:,2:5); end
            golpe = @(t) P.tau_patada*(t >= P.t_patada && t < P.t_patada + P.dur_patada);
            ensayo = Cubo.escenario(P.x0, cs.t_final, tau_d=golpe, sesgo=P.sesgo, ...
                                    errores=errores, retardo=P.retardo);
            [t, X, U] = Cubo.simular(P, c, ensayo);
        end

        function [py, lin] = leerReferencias(res)
            % Impide comparar con archivos truncados o con columnas de otra version.
            ruta = fullfile(res, 'validacion_python.csv');
            rutaLin = fullfile(res, 'lineal_python.csv');
            ayuda = 'Regenera los CSV desde la raiz con python python/entrega.py.';
            if ~isfile(ruta) || ~isfile(rutaLin)
                error('Cubo:SinReferencia', 'Falta la referencia de Python. %s', ayuda);
            end
            py = readtable(ruta, 'TextType', 'string');
            lin = readtable(rutaLin, 'TextType', 'string');
            columnas = {'caso','t','theta','theta_dot','w','i','u'};
            if ~isequal(py.Properties.VariableNames, columnas) || ~isstring(py.caso) || ...
                    ~all(varfun(@isnumeric, py(:,2:end), 'OutputFormat','uniform')) || ...
                    ~all(isfinite(py{:,2:end}), 'all')
                error('Cubo:Trayectorias', 'Columnas o muestras de trayectoria invalidas. %s', ayuda);
            end
            for cs = Validacion.casos()'
                t = py.t(py.caso == cs.nombre);
                esperado = (0:round(cs.t_final/Cubo.TS))'*Cubo.TS;
                if ~isequal(size(t), size(esperado)) || any(abs(t - esperado) > 1e-10)
                    error('Cubo:Muestreo', 'Muestreo incompleto o desordenado en %s. %s', cs.nombre, ayuda);
                end
            end
            nombres = ["A" + repelem(1:4,4) + repmat(1:4,1,4), "K" + (1:4), "Kp", "Ki", "Kd", ...
                       "KI" + (1:5), "Kw"];
            if ~isequal(lin.Properties.VariableNames, {'magnitud','valor'}) || ...
                    ~isequal(lin.magnitud, nombres') || ~isnumeric(lin.valor) || ~all(isfinite(lin.valor))
                error('Cubo:Lineal', 'Jacobiano o ganancias incompletos o desordenados. %s', ayuda);
            end
        end

        function T = comparar(mdl, res)
            % Un unico registro de ruido evita comparar generadores aleatorios distintos.
            [py, lin] = Validacion.leerReferencias(res);
            ruido = readmatrix(fullfile(res, 'errores_sensores.csv'));
            t_esperado = (0:round(max(py.t)/Cubo.TS))'*Cubo.TS;
            if ~isequal(size(ruido),[numel(t_esperado),5]) || any(~isfinite(ruido),'all') || ...
                    any(abs(ruido(:,1) - t_esperado) > 1e-12)
                error('Cubo:Sensores','Registro de perturbaciones incompleto o desordenado.');
            end
            filas = {}; tray = struct();
            for cs = Validacion.casos()'
                P = Cubo.paramSimulink(cs.completo, cs.ctrl, [cs.theta0*Cubo.DEG; 0; 0; 0], ...
                    sesgo=cs.sesgo*Cubo.DEG, sensores=cs.completo, errores=ruido, ...
                    retardo=cs.retardo, tau_patada=Cubo.TORQUE_GOLPE_NM*cs.golpe);
                r = py(py.caso == cs.nombre, :);
                ref = [r.theta r.theta_dot r.w r.i];
                caida = @(t, X) min([t(abs(X(:,1)) > Cubo.ANGULO_CAIDA); NaN]);
                filas(end+1,:) = {cs.nombre, "python", 0, 0, 0, 0, 0, caida(r.t, ref)}; %#ok<AGROW>
                for fuente = ["matlab", "simulink"]
                    [t, X, U] = Validacion.simularCaso(cs, P, fuente, mdl);
                    fin = find(abs(ref(:,1)) > Cubo.ANGULO_CAIDA, 1);
                    if isempty(fin), fin = height(r); end
                    n = fin - 1;
                    if numel(t) < n || any(~isfinite([X U]),'all')
                        error('Cubo:Duracion','Trayectoria truncada o no finita en %s.',cs.nombre);
                    end
                    if cs.completo
                        Validacion.verificarActuador(X, U, P);
                    end
                    % La duracion se verifica completa; el error, solo hasta el horizonte.
                    fin = min(fin, round(Validacion.HORIZONTE_S/Cubo.TS) + 1);
                    n = fin - 1;
                    e = max(abs(X(1:min(end,fin),:) - ref(1:min(size(X,1),fin),:)), [], 1);
                    eu = max(abs(U(1:n) - r.u(1:n)));
                    err = [e(1:2)/Cubo.DEG e(3)/Cubo.RPM e(4) eu];
                    if any(err > Validacion.TOLERANCIA)
                        error('Cubo:Error','%s en %s supera tolerancia: %s',cs.nombre,fuente,mat2str(err));
                    end
                    t_caida = caida(t, X);
                    % Simulink se detiene al cruzar los 45 grados.
                    if t(end) < cs.t_final - P.Ts, t_caida = t(end); end
                    filas(end+1,:) = {cs.nombre, fuente, err(1), err(2), err(3), ...
                        err(4), err(5), t_caida}; %#ok<AGROW>
                    tray.(cs.nombre).(fuente) = {t, X};
                end
                tray.(cs.nombre).python = {r.t, ref};
            end
            T = cell2table(filas, 'VariableNames', ...
                {'caso', 'fuente', 'err_theta_deg', 'err_giro_deg_s', 'err_w_rpm', ...
                 'err_i_A', 'err_u_V', 't_caida_s'});
            T.fuente = string(T.fuente); T.caso = string(T.caso);
            p1 = Cubo.parametros(false); [A, ~] = Cubo.linealizar(p1); P = Cubo.paramSimulink(false);
            mat = [reshape(A', 1, []), P.K, P.Kp, P.Ki, P.Kd, P.K_lqi, P.Kw]';
            discrepancia = abs(mat - lin.valor)./max(abs(lin.valor), 1e-12);
            if any(~isfinite(discrepancia) | discrepancia > 1e-9)
                error('Cubo:Diseno', 'El Jacobiano o las ganancias difieren de Python. Revisa la sintonia.');
            end
            sys = CuboSimulink.linealizarSimulink(mdl); polos = @(M) sortrows([real(M) imag(M)]);
            err_polos = @(M) max(abs(polos(eig(M)) - polos(eig(A))), [], 'all')/max(abs(eig(A)));
            T = [T; {"lineal", "matlab", max(discrepancia), NaN, NaN, NaN, NaN, NaN};
                {"linearize", "simulink", err_polos(sys.A), NaN, NaN, NaN, NaN, NaN}];
            writetable(T, fullfile(res, 'validacion.csv'));
            Validacion.exportarMargenes(res);
            if ~isfolder(fullfile(res,'figuras')), mkdir(fullfile(res,'figuras')); end
            Validacion.figuraValidacion(tray, fullfile(res, 'figuras', 'fig_validacion.png'));
            Validacion.imagenesSimulink(mdl, fullfile(res, 'figuras'));
        end

        function verificarActuador(X, U, P)
            % Evita aceptar un modelo que omita la saturacion en una de las implementaciones.
            tol = 1e-9;
            if any(abs(X(:,4)) > P.I_max_A + tol) || any(abs(U) > P.V_max + tol)
                error('Cubo:Actuador', 'La simulacion supera los limites del ESCON.');
            end
        end

        function exportarMargenes(res)
            % Registra el limite inferior del PID continuo sobre la planta viscosa del A1.
            p1 = Cubo.parametros(false);
            e = Cubo.estabilidad(p1, Cubo.pidPolos(p1));
            writetable(table(["margen_ganancia_dB"; "margen_fase_deg"; "cruce_ganancia_rad_s"], ...
                [e.Gm_dB; e.Pm_deg; e.Wcp], ...
                'VariableNames', {'magnitud', 'valor'}), fullfile(res, 'margenes_matlab.csv'));
        end

        function figuraValidacion(tray, archivo)
            % Superpone theta (LQR con golpe) y velocidad de rueda (PID con sesgo) en cada entorno.
            f = figure('Visible', 'off', 'Position', [0 0 900 330]); theme(f, 'light');
            paneles = {'E2_lqr', 1, 1/Cubo.DEG, '\theta [°]'; 'E3_pid', 3, 1/Cubo.RPM, '\omega_w [rpm]'};
            estilos = {'python', '-', 'Python'; 'matlab', '--', 'MATLAB'; 'simulink', ':', 'Simulink'};
            for k = 1:2
                subplot(1, 2, k); hold on; grid on;
                for s = estilos'
                    d = tray.(paneles{k,1}).(s{1});
                    plot(d{1}, d{2}(:, paneles{k,2})*paneles{k,3}, s{2}, ...
                        'LineWidth', 1.3, 'DisplayName', s{3});
                end
                xlabel('Tiempo [s]'); ylabel(paneles{k,4}); legend('Location', 'best');
            end
            exportgraphics(f, archivo, 'Resolution', 200); close(f);
        end

        function imagenesSimulink(mdl, carpeta)
            % Exporta el nivel superior y la planta del modelo Simulink como PNG para el informe.
            for nombre = ["cubo","Planta","Driver","Sensores","Retardo","Controlador", ...
                          "Controlador/PID","Controlador/PIDrueda","Controlador/LQR","Controlador/LQI"]
                ruta = string(mdl);
                if nombre ~= "cubo", ruta = ruta + "/" + nombre; end
                archivo = "fig_simulink_" + lower(replace(nombre, "/", "_")) + ".png";
                print(char("-s" + ruta), '-dpng', '-r200', fullfile(carpeta, archivo));
            end
        end
    end
end
