classdef CuboSimulink
    % Construye cubo.slx y contrasta las trayectorias de Simulink y MATLAB con Python.

    methods (Static)
        function sys = linealizarSimulink(mdl)
            % Linealiza la planta de cubo.slx entre el voltaje saturado y el estado x.
            assignin('base', 'P', Cubo.paramSimulink(false, 1, zeros(4, 1)));
            io = [linio([mdl '/Saturacion'], 1, 'openinput'); linio([mdl '/Planta'], 1, 'openoutput')];
            sys = linearize(mdl, io);
        end

        function mdl = construirSimulink(archivo)
            % Construye el diagrama reproducible con el mismo paso RK4 que MATLAB.
            [carpeta, mdl] = fileparts(archivo);
            if ~isfolder(carpeta), mkdir(carpeta); end
            if bdIsLoaded(mdl), close_system(mdl, 0); end
            new_system(mdl);
            set_param(mdl, 'Solver', 'ode4', 'FixedStep', num2str(Cubo.TS/Cubo.SUBPASOS), 'StopTime', '3', ...
                'ReturnWorkspaceOutputs', 'on', 'PreLoadFcn', 'P = Cubo.paramSimulink();');
            ts = {'SampleTime', 'P.Ts'};
            CuboSimulink.construirPlanta(mdl);
            CuboSimulink.construirSensor(mdl, ts);
            CuboSimulink.construirPID(mdl, ts);
            CuboSimulink.construirLQR(mdl);
            CuboSimulink.construirDriver(mdl);
            CuboSimulink.conectarModelo(mdl, ts);
            save_system(mdl, archivo);
        end

        function construirPlanta(mdl)
            % Acopla motor y rueda al cubo y detiene la simulacion al apoyar una cara.
            pl = CuboSimulink.subsistema(mdl, 'Planta');
            CuboSimulink.construirMotor(pl);
            CuboSimulink.construirFriccion(pl);
            CuboSimulink.construirMecanica(pl);
            CuboSimulink.armar(pl, ...
                {{'u','in'}, {'tau_d','in'}, {'Mux','mux','Inputs','4'}, {'x','out'}, {'AbsTheta','abs'}, ...
                 {'Caida','cmp','relop','>','const','P.angulo_caida'}, {'Detener','stop'}}, ...
                {'u/1','Motor/1'; 'Mecanica/3','Motor/2'; 'Mecanica/3','Friccion/1'; 'Motor/1','Mecanica/1';
                 'Friccion/1','Mecanica/2'; 'tau_d/1','Mecanica/3';
                 'Mecanica/1','Mux/1'; 'Mecanica/2','Mux/2';
                 'Mecanica/3','Mux/3'; 'Motor/2','Mux/4'; 'Mux/1','x/1'; 'Mecanica/1','AbsTheta/1';
                 'AbsTheta/1','Caida/1'; 'Caida/1','Detener/1'});
        end

        function construirMotor(pl)
            % Conserva la corriente como estado para representar la inductancia del motor.
            CuboSimulink.armar(CuboSimulink.subsistema(pl, 'Motor'), ...
                {{'u','in'}, {'w','in'}, {'Suma','sum','Inputs','+--'}, {'InvL','gain','Gain','1/P.L'}, ...
                 {'Int_i','int','InitialCondition','P.x0(4)'}, ...
                 {'R','gain','Gain','P.R'}, {'Ke','gain','Gain','P.K_t'}, ...
                 {'Kt','gain','Gain','P.K_t'}, {'tau_m','out'}, {'i','out'}}, ...
                {'u/1','Suma/1'; 'R/1','Suma/2'; 'Ke/1','Suma/3';
                 'w/1','Ke/1'; 'Suma/1','InvL/1'; 'InvL/1','Int_i/1';
                 'Int_i/1','R/1'; 'Int_i/1','Kt/1'; 'Kt/1','tau_m/1'; 'Int_i/1','i/1'});
        end

        function construirFriccion(pl)
            % Representa las perdidas de la rueda incluso al invertir el giro.
            CuboSimulink.armar(CuboSimulink.subsistema(pl, 'Friccion'), ...
                {{'w','in'}, {'Escala','gain','Gain','1/P.w_suave'}, {'Tanh','trig','Operator','tanh'}, ...
                 {'Coulomb','gain','Gain','P.tau_c'}, ...
                 {'Viscosa','gain','Gain','P.b_w'}, {'Abs','abs'}, {'Prod','prod'}, ...
                 {'Arrastre','gain','Gain','P.c_d'}, {'Suma','sum','Inputs','+++'}, {'tau_f','out'}}, ...
                {'w/1','Escala/1'; 'Escala/1','Tanh/1'; 'Tanh/1','Coulomb/1';
                 'Coulomb/1','Suma/1'; 'w/1','Viscosa/1';
                 'Viscosa/1','Suma/2'; 'w/1','Abs/1'; 'w/1','Prod/1'; 'Abs/1','Prod/2'; 'Prod/1','Arrastre/1';
                 'Arrastre/1','Suma/3'; 'Suma/1','tau_f/1'});
        end

        function construirMecanica(pl)
            % Aplica los torques opuestos de la rueda y la estructura sobre la arista.
            CuboSimulink.armar(CuboSimulink.subsistema(pl, 'Mecanica'), ...
                {{'tau_m','in'}, {'tau_f','in'}, {'tau_d','in'}, {'Torques','sum','Inputs','+-++'}, ...
                 {'InvI','gain','Gain','1/P.I_barra'}, {'Int_dth','int','InitialCondition','P.x0(2)'}, ...
                 {'Int_th','int','InitialCondition','P.x0(1)'}, ...
                 {'Sin','trig','Operator','sin'}, {'Grav','gain','Gain','P.M_grav'}, ...
                 {'Rueda','sum','Inputs','+-'}, {'InvIw','gain','Gain','1/P.I_rueda'}, ...
                 {'Relativa','sum','Inputs','+-'}, ...
                 {'Int_w','int','InitialCondition','P.x0(3)'}, ...
                 {'theta','out'}, {'theta_dot','out'}, {'w','out'}}, ...
                {'Grav/1','Torques/1'; 'tau_m/1','Torques/2'; 'tau_f/1','Torques/3'; 'tau_d/1','Torques/4';
                 'Torques/1','InvI/1'; 'InvI/1','Int_dth/1';
                 'Int_dth/1','Int_th/1'; 'Int_th/1','Sin/1'; 'Sin/1','Grav/1';
                 'Int_th/1','theta/1'; 'Int_dth/1','theta_dot/1'; 'tau_m/1','Rueda/1'; 'tau_f/1','Rueda/2';
                 'Rueda/1','InvIw/1'; 'InvIw/1','Relativa/1';
                 'InvI/1','Relativa/2'; 'Relativa/1','Int_w/1'; 'Int_w/1','w/1'});
        end

        function construirSensor(mdl, ts)
            % Muestrea el estado y permite estudiar errores de la IMU en la inclinacion.
            CuboSimulink.armar(CuboSimulink.subsistema(mdl, 'Sensor'), ...
                {{'x','in'}, {'Sesgo','cte','Value','[P.sesgo;0;0;0]'}, ...
                 [{'Ruido','rand','Mean','0','Variance','1','Seed','0'}, ts], ...
                 {'Escala','gain','Gain','[P.ruido_std;0;0;0]'}, ...
                 {'Suma','sum','Inputs','+++'}, [{'Muestreo','zoh'}, ts], {'y','out'}}, ...
                {'x/1','Suma/1'; 'Sesgo/1','Suma/2'; 'Ruido/1','Escala/1';
                 'Escala/1','Suma/3'; 'Suma/1','Muestreo/1'; 'Muestreo/1','y/1'});
        end

        function construirPID(mdl, ts)
            % Suspende la integracion al saturar por voltaje o por corriente.
            CuboSimulink.armar(CuboSimulink.subsistema(mdl, 'PID'), ...
                {{'y','in'}, {'Separa','demux','Outputs','4'}, ...
                 {'Libre','term'}, {'Ts','gain','Gain','P.Ts'}, ...
                 {'Candidato','sum','Inputs','++'}, [{'Integral','delay','InitialCondition','0'}, ts], ...
                 {'Kp','gain','Gain','P.Kp'}, {'Ki','gain','Gain','P.Ki'}, {'Kd','gain','Gain','P.Kd'}, ...
                 {'Torque','sum','Inputs','+++'}, ...
                 {'AVoltaje','gain','Gain','P.R/P.K_t'}, {'u','out'}, {'AbsU','abs'}, ...
                 {'Vmax','cte','Value','P.V_max'}, {'NoSatura','rel','Operator','<'}, ...
                 {'Ke','gain','Gain','P.K_t'}, {'Resistiva','sum','Inputs','+-'}, ...
                 {'AbsR','abs'}, {'NoLimita','cmp','relop','<','const','P.R*P.I_max_A'}, ...
                 {'LibreAmbos','logica','Operator','AND','Inputs','2'}, ...
                 {'ADouble','conv','OutDataTypeStr','double'}, ...
                 {'Habilita','prod'}, {'Nueva','sum','Inputs','++'}}, ...
                {'y/1','Separa/1'; 'Separa/4','Libre/1'; 'Separa/1','Ts/1';
                 'Ts/1','Candidato/1'; 'Integral/1','Candidato/2';
                 'Separa/1','Kp/1'; 'Candidato/1','Ki/1'; 'Separa/2','Kd/1';
                 'Kp/1','Torque/1'; 'Ki/1','Torque/2';
                 'Kd/1','Torque/3'; 'Torque/1','AVoltaje/1';
                 'AVoltaje/1','u/1'; 'AVoltaje/1','AbsU/1'; 'AbsU/1','NoSatura/1';
                 'Vmax/1','NoSatura/2'; 'NoSatura/1','LibreAmbos/1';
                 'Separa/3','Ke/1'; 'AVoltaje/1','Resistiva/1'; 'Ke/1','Resistiva/2';
                 'Resistiva/1','AbsR/1'; 'AbsR/1','NoLimita/1'; 'NoLimita/1','LibreAmbos/2';
                 'LibreAmbos/1','ADouble/1';
                 'ADouble/1','Habilita/1'; 'Ts/1','Habilita/2';
                 'Habilita/1','Nueva/1'; 'Integral/1','Nueva/2'; 'Nueva/1','Integral/1'});
        end

        function construirLQR(mdl)
            % Realimenta los cuatro estados para tener en cuenta el giro de la rueda.
            CuboSimulink.armar(CuboSimulink.subsistema(mdl, 'LQR'), ...
                {{'y','in'}, {'K','gain','Gain','-P.K','Multiplication','Matrix(K*u)'}, {'u','out'}}, ...
                {'y/1','K/1'; 'K/1','u/1'});
        end

        function construirDriver(mdl)
            % La rueda cambia de velocidad entre muestras. El limite sigue su fem instantanea.
            ruta = CuboSimulink.subsistema(mdl, 'Driver');
            CuboSimulink.armar(ruta, ...
                {{'Orden','in'}, {'Estado','in'}, {'Separa','demux','Outputs','[2 1 1]'}, ...
                 {'Cubo','term'}, {'Corriente','term'}, {'Ke','gain','Gain','P.K_t'}, ...
                 {'Resistiva','sum','Inputs','+-'}, ...
                 {'LimiteI','sat','UpperLimit','P.R*P.I_max_A','LowerLimit','-P.R*P.I_max_A'}, ...
                 {'Tension','sum','Inputs','++'}, {'u','out'}}, ...
                {'Estado/1','Separa/1'; 'Separa/1','Cubo/1'; 'Separa/3','Corriente/1';
                 'Separa/2','Ke/1'; 'Orden/1','Resistiva/1'; 'Ke/1','Resistiva/2';
                 'Resistiva/1','LimiteI/1'; 'LimiteI/1','Tension/1'; 'Ke/1','Tension/2';
                 'Tension/1','u/1'});
            Simulink.Annotation(ruta, 'El puente limita la corriente antes de saturar el voltaje.');
        end

        function conectarModelo(mdl, ts)
            % Selecciona el regulador y registra la respuesta al mismo golpe en ambos casos.
            CuboSimulink.armar(mdl, ...
                {{'Seleccion','cte','Value','P.controlador'}, {'Controlador','mport','Inputs','2'}, ...
                 {'Saturacion','sat','UpperLimit','P.V_max','LowerLimit','-P.V_max'}, ...
                 {'GolpeInicio','step','Time','P.t_patada','Before','0','After','P.tau_patada'}, ...
                 {'GolpeFin','step','Time','P.t_patada + P.dur_patada', ...
                  'Before','0','After','-P.tau_patada'}, ...
                 {'Golpe','sum','Inputs','++'}, ...
                 [{'RegistroX','tows','VariableName','x_sim','SaveFormat','Array'}, ts], ...
                 [{'RegistroU','tows','VariableName','u_sim','SaveFormat','Array'}, ts]}, ...
                {'Planta/1','Sensor/1'; 'Sensor/1','PID/1'; 'Sensor/1','LQR/1'; 'Seleccion/1','Controlador/1';
                 'PID/1','Controlador/2'; 'LQR/1','Controlador/3';
                 'Controlador/1','Driver/1'; 'Planta/1','Driver/2';
                 'Driver/1','Saturacion/1'; 'Saturacion/1','Planta/1';
                 'GolpeInicio/1','Golpe/1'; 'GolpeFin/1','Golpe/2';
                 'Golpe/1','Planta/2'; 'Planta/1','RegistroX/1';
                 'Saturacion/1','RegistroU/1'});
        end

        function ruta = subsistema(padre, nombre)
            % Crea un subsistema vacio dentro de padre y devuelve su ruta.
            ruta = [padre '/' nombre];
            add_block('simulink/Ports & Subsystems/Subsystem', ruta);
            Simulink.SubSystem.deleteContents(ruta);
        end

        function armar(ruta, bloques, lineas)
            % Traduce el catalogo de bloques en conexiones y ordena el diagrama.
            lib = struct('in','simulink/Sources/In1', 'out','simulink/Sinks/Out1', ...
                 'gain','simulink/Math Operations/Gain', ...
                'sum','simulink/Math Operations/Sum', ...
                 'prod','simulink/Math Operations/Product', 'abs','simulink/Math Operations/Abs', ...
                'trig','simulink/Math Operations/Trigonometric Function', ...
                 'int','simulink/Continuous/Integrator', ...
                'mux','simulink/Signal Routing/Mux', 'demux','simulink/Signal Routing/Demux', ...
                 'mport','simulink/Signal Routing/Multiport Switch', ...
                'cte','simulink/Sources/Constant', 'step','simulink/Sources/Step', ...
                 'rand','simulink/Sources/Random Number', ...
                'tows','simulink/Sinks/To Workspace', ...
                 'stop','simulink/Sinks/Stop Simulation', 'term','simulink/Sinks/Terminator', ...
                'zoh','simulink/Discrete/Zero-Order Hold', ...
                 'delay','simulink/Discrete/Unit Delay', 'sat','simulink/Discontinuities/Saturation', ...
                'rel','simulink/Logic and Bit Operations/Relational Operator', ...
                 'cmp','simulink/Logic and Bit Operations/Compare To Constant', ...
                'logica','simulink/Logic and Bit Operations/Logical Operator', ...
                'conv','simulink/Signal Attributes/Data Type Conversion');
            for k = 1:numel(bloques)
                b = bloques{k};
                add_block(lib.(b{2}), [ruta '/' b{1}], b{3:end});
            end
            for k = 1:size(lineas, 1), add_line(ruta, lineas{k,1}, lineas{k,2}, 'autorouting', 'smart'); end
            Simulink.BlockDiagram.arrangeSystem(ruta);
        end

        function c = casos()
            % Repite los casos sin ruido exportados por Python (1 PID, 2 LQR).
            c = cell2struct({'a1_pid' false 1 5 3 true 0;
                            'a2_pid' true 1 5 3 true 0; 'a2_lqr' true 2 5 3 true 0;
                'sesgo_pid' true 1 0 20 false 1; 'sesgo_lqr' true 2 0 20 false 1}, ...
                {'nombre', 'completo', 'ctrl', 'theta0', 't_final', 'golpe', 'sesgo'}, 2);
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
            if P.controlador == 1, c = struct('tipo', 'pid', 'Kp', P.Kp, 'Ki', P.Ki, 'Kd', P.Kd);
            else, c = struct('tipo', 'lqr', 'K', P.K); end
            golpe = @(t) P.tau_patada*(t >= P.t_patada && t < P.t_patada + P.dur_patada);
            ensayo = Cubo.escenario(P.x0, cs.t_final, tau_d=golpe, sesgo=P.sesgo);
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
            for cs = CuboSimulink.casos()'
                t = py.t(py.caso == cs.nombre);
                esperado = (0:round(cs.t_final/Cubo.TS))'*Cubo.TS;
                if ~isequal(size(t), size(esperado)) || any(abs(t - esperado) > 1e-10)
                    error('Cubo:Muestreo', 'Muestreo incompleto o desordenado en %s. %s', cs.nombre, ayuda);
                end
            end
            nombres = ["A" + repelem(1:4,4) + repmat(1:4,1,4), "K" + (1:4), "Kp", "Ki", "Kd"];
            if ~isequal(lin.Properties.VariableNames, {'magnitud','valor'}) || ...
                    ~isequal(lin.magnitud, nombres') || ~isnumeric(lin.valor) || ~all(isfinite(lin.valor))
                error('Cubo:Lineal', 'Jacobiano o ganancias incompletos o desordenados. %s', ayuda);
            end
        end

        function T = validar()
            % Contrasta las trayectorias y el diseno lineal con las referencias de Python.
            raiz = fileparts(fileparts(mfilename('fullpath')));
            res = fullfile(raiz, 'resultados');
            [py, lin] = CuboSimulink.leerReferencias(res);
            mdl = CuboSimulink.construirSimulink(fullfile(raiz, 'simulink', 'cubo.slx'));
            filas = {}; tray = struct();
            for cs = CuboSimulink.casos()'
                P = Cubo.paramSimulink(cs.completo, cs.ctrl, [cs.theta0*Cubo.DEG; 0; 0; 0], ...
                    sesgo=cs.sesgo*Cubo.DEG, tau_patada=Cubo.TORQUE_GOLPE_NM*cs.golpe);
                r = py(py.caso == cs.nombre, :);
                ref = [r.theta r.theta_dot r.w r.i];
                caida = @(t, X) min([t(abs(X(:,1)) > Cubo.ANGULO_CAIDA); NaN]);
                filas(end+1,:) = {cs.nombre, "python", 0, 0, 0, 0, caida(r.t, ref)}; %#ok<AGROW>
                for fuente = ["matlab", "simulink"]
                    [t, X, U] = CuboSimulink.simularCaso(cs, P, fuente, mdl);
                    n = min(numel(t), height(r)) - 1;
                    if cs.completo
                        CuboSimulink.verificarActuador(X, U, P);
                    end
                    e = max(abs(X(1:n,:) - ref(1:n,:)), [], 1);
                    t_caida = caida(t, X);
                    % Simulink se detiene al cruzar los 45 grados.
                    if t(end) < cs.t_final - P.Ts, t_caida = t(end); end
                    filas(end+1,:) = {cs.nombre, fuente, e(1)/Cubo.DEG, e(3)/Cubo.RPM, e(4), ...
                        max(abs(U(1:n) - r.u(1:n))), t_caida}; %#ok<AGROW>
                    tray.(cs.nombre).(fuente) = {t, X};
                end
                tray.(cs.nombre).python = {r.t, ref};
            end
            T = cell2table(filas, 'VariableNames', ...
                {'caso', 'fuente', 'err_theta_deg', 'err_w_rpm', 'err_i_A', 'err_u_V', 't_caida_s'});
            T.fuente = string(T.fuente); T.caso = string(T.caso);
            p1 = Cubo.parametros(false); [A, ~] = Cubo.linealizar(p1); P = Cubo.paramSimulink(false);
            mat = [reshape(A', 1, []), P.K, P.Kp, P.Ki, P.Kd]';
            discrepancia = abs(mat - lin.valor)./max(abs(lin.valor), 1e-12);
            if any(~isfinite(discrepancia) | discrepancia > 1e-6)
                error('Cubo:Diseno', 'El Jacobiano o las ganancias difieren de Python. Revisa la sintonia.');
            end
            sys = CuboSimulink.linealizarSimulink(mdl); polos = @(M) sortrows([real(M) imag(M)]);
            err_polos = @(M) max(abs(polos(eig(M)) - polos(eig(A))), [], 'all')/max(abs(eig(A)));
            T = [T; {"lineal", "matlab", max(discrepancia), NaN, NaN, NaN, NaN};
                {"linearize", "simulink", err_polos(sys.A), NaN, NaN, NaN, NaN}];
            writetable(T, fullfile(res, 'validacion.csv'));
            CuboSimulink.exportarMargenes(res);
            CuboSimulink.figuraValidacion(tray, fullfile(raiz, 'informe', 'figuras', 'fig_validacion.png'));
            CuboSimulink.imagenesSimulink(mdl, fullfile(raiz, 'informe', 'figuras'));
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
            paneles = {'a2_lqr', 1, 1/Cubo.DEG, '\theta [°]'; 'sesgo_pid', 3, 1/Cubo.RPM, '\omega_w [rpm]'};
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
            for s = {mdl, 'fig_simulink_cubo'; [mdl '/Planta'], 'fig_simulink_planta'}'
                print(['-s' s{1}], '-dpng', '-r200', fullfile(carpeta, [s{2} '.png']));
            end
        end
    end
end
