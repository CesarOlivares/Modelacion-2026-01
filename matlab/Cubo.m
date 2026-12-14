classdef Cubo
    % Cubo de reaccion de un eje: modelo, linealizacion, PID, LQR, simulacion y modelo Simulink.
    % Traduccion de python/cubo.py con las mismas convenciones: x = [theta; theta_dot; w; i], u = voltaje [V].
    % Uso: Cubo.validar() construye simulink/cubo.slx y compara Python, MATLAB y Simulink.
    %      runtests('test_cubo') ejecuta las pruebas. No requiere Control System Toolbox.

    properties (Constant)
        G = 9.81
        TS = 2e-3              % periodo de muestreo del controlador [s]
        SUBPASOS = 10          % pasos RK4 por periodo: h = 0,2 ms, bajo L/R = 0,59 ms
        ANGULO_CAIDA = pi/4    % a 45 grados el cubo apoya una cara y el modelo deja de valer
        W_SUAVE = 0.1          % rad/s, regularizacion tanh del signo en la friccion de Coulomb
        DEG = pi/180
        RPM = 2*pi/60
    end

    methods (Static)
        function p = parametros(completo)
            % Parametros fisicos (Bobrow 2020 Tab. I y II; maxon EC 45 flat 251601). completo = false quita la friccion seca (Avance 1).
            if nargin < 1, completo = true; end
            p = struct('lado', 0.15, 'm_cubo', 0.70, 'm_rueda', 0.15, 'I_cubo', 3.75e-3, 'I_rueda', 1.25e-4, ...
                'tau_c', 2.46e-3, 'b_w', 1.06e-5, 'c_d', 1.70e-8, 'R', 0.978, 'L', 0.573e-3, 'K_t', 33.5e-3, 'V_max', 24);
            if ~completo, p.tau_c = 0; p.c_d = 0; end
            p.d = p.lado*sqrt(2)/2;
            p.M_grav = (p.m_cubo + p.m_rueda)*Cubo.G*p.d;
            p.I_barra = p.I_cubo + (p.m_cubo + p.m_rueda)*p.d^2;
        end

        function tau = friccion(w, p)
            % Friccion de la rueda: Coulomb regularizado + viscoso + arrastre (Bobrow, ec. 36).
            tau = p.tau_c*tanh(w/Cubo.W_SUAVE) + p.b_w*w + p.c_d*w.*abs(w);
        end

        function dx = derivadas(x, u, p, tau_d)
            % Ecuaciones de Euler-Lagrange del cubo con rueda y motor. x es 4 x n: una columna por estado evaluado.
            if nargin < 4, tau_d = 0; end
            tau_m = p.K_t*x(4,:); tau_f = Cubo.friccion(x(3,:), p);
            theta_dd = (p.M_grav*sin(x(1,:)) - tau_m + tau_f + tau_d)/p.I_barra;
            dx = [x(2,:); theta_dd; (tau_m - tau_f)/p.I_rueda - theta_dd; (u - p.R*x(4,:) - p.K_t*x(3,:))/p.L];
        end

        function [A, B] = linealizar(p)
            % Jacobianos en x = 0, u = 0 por diferencias centrales (cada columna de e*I es una perturbacion).
            e = 1e-6; I = eye(4); z = zeros(4, 1);
            A = (Cubo.derivadas(e*I, 0, p) - Cubo.derivadas(-e*I, 0, p))/(2*e);
            B = (Cubo.derivadas(z, e, p) - Cubo.derivadas(z, -e, p))/(2*e);
        end

        function [Ad, Bd] = discretizar(A, B, Ts)
            % Equivalente discreto con retenedor de orden cero (exponencial de la matriz aumentada).
            [n, m] = size(B);
            E = expm([A B; zeros(m, n + m)]*Ts);
            Ad = E(1:n, 1:n); Bd = E(1:n, n+1:end);
        end

        function c = routh(coef)
            % Primera columna de la tabla de Routh-Hurwitz (coeficientes en orden descendente).
            coef = coef(:).'/coef(1); n = numel(coef); m = ceil(n/2);
            T = zeros(n, m + 1);
            T(1, 1:numel(coef(1:2:end))) = coef(1:2:end); T(2, 1:numel(coef(2:2:end))) = coef(2:2:end);
            for f = 3:n
                piv = T(f-1, 1); if piv == 0, piv = 1e-12; end
                T(f, 1:m) = (piv*T(f-2, 2:m+1) - T(f-2, 1)*T(f-1, 2:m+1))/piv;
            end
            c = T(:, 1);
        end

        function c = pidPolos(p, wn, zeta, p3)
            % PID por asignacion de polos: I s^3 + Kd s^2 + (Kp - Mg) s + Ki = I (s + p3)(s^2 + 2 zeta wn s + wn^2).
            I = p.I_barra;
            c = struct('tipo', 'pid', 'Kp', p.M_grav + I*(wn^2 + 2*zeta*wn*p3), 'Ki', I*p3*wn^2, 'Kd', I*(p3 + 2*zeta*wn));
        end

        function Acl = lazoCerradoPID(A, B, c, p)
            % Lazo cerrado lineal con la integral de theta como quinto estado; u = (R/K_t) tau.
            k = p.R/p.K_t;
            Acl = [A + B*k*[c.Kp c.Kd 0 0], B*k*c.Ki; 1 0 0 0 0];
        end

        function [c, Ad, Bd] = lqrDiscreto(p, maximos, Ts)
            % LQR discreto (dlqr) con pesos de Bryson: Q = diag(1/x_max^2), R = 1/V_max^2.
            [A, B] = Cubo.linealizar(p); [Ad, Bd] = Cubo.discretizar(A, B, Ts);
            c = struct('tipo', 'lqr', 'K', dlqr(Ad, Bd, diag(1./maximos(:).^2), 1/p.V_max^2));
        end

        function r = estabilidad(p, c)
            % Polos, Routh y margenes del lazo L(s) = -C(s) G(s) con G = theta/u y el PID en voltaje (Control System Toolbox).
            [A, B] = Cubo.linealizar(p);
            G = ss(A, B, [1 0 0 0], 0); C = p.R/p.K_t*pid(c.Kp, c.Ki, c.Kd);
            [Gm, Pm, ~, Wcp] = margin(-C*G);
            Acl = Cubo.lazoCerradoPID(A, B, c, p);
            r = struct('polos_la', eig(A), 'polos_lc', eig(Acl), 'routh_la', Cubo.routh(poly(A)), ...
                'routh_lc', Cubo.routh(poly(Acl)), 'Gm_dB', 20*log10(Gm), 'Pm_deg', Pm, 'Wcp', Wcp, ...
                'zpk_G', zpk(G), 'L', -C*G);
        end

        function sys = linealizarSimulink(mdl)
            % Linealiza la planta de cubo.slx entre el voltaje saturado y el estado x (Simulink Control Design).
            assignin('base', 'P', Cubo.paramSimulink(false, 1, zeros(4, 1)));
            io = [linio([mdl '/Saturacion'], 1, 'openinput'); linio([mdl '/Planta'], 1, 'openoutput')];
            sys = linearize(mdl, io);
        end

        function [u, integral] = ley(c, y, integral, p, Ts)
            % Voltaje saturado del controlador. PID: derivada del giroscopio e integracion condicional (antienrollamiento).
            if strcmp(c.tipo, 'pid')
                candidato = integral + y(1)*Ts;
                u = p.R/p.K_t*(c.Kp*y(1) + c.Ki*candidato + c.Kd*y(2));
                if abs(u) < p.V_max, integral = candidato; end
            else
                u = -c.K*y;
            end
            u = min(max(u, -p.V_max), p.V_max);
        end

        function [t, X, U] = simular(p, c, x0, t_final, op)
            % Modelo no lineal con control digital (retenedor, Ts) y RK4 de paso Ts/SUBPASOS; el estado se congela al caer.
            arguments
                p struct; c struct; x0 (4,1) double; t_final (1,1) double
                op.tau_d = @(t) 0; op.sesgo = 0; op.Ts = Cubo.TS
            end
            Ts = op.Ts; h = Ts/Cubo.SUBPASOS; pasos = round(t_final/Ts);
            t = (0:pasos)'*Ts; X = zeros(pasos + 1, 4); U = zeros(pasos + 1, 1);
            x = x0; X(1,:) = x'; integral = 0;
            for k = 1:pasos
                y = x; y(1) = y(1) + op.sesgo;
                [U(k), integral] = Cubo.ley(c, y, integral, p, Ts);
                if abs(x(1)) <= Cubo.ANGULO_CAIDA
                    for j = 0:Cubo.SUBPASOS - 1
                        f = @(xx, s) Cubo.derivadas(xx, U(k), p, op.tau_d(t(k) + j*h + s));
                        k1 = f(x, 0); k2 = f(x + h/2*k1, h/2); k3 = f(x + h/2*k2, h/2); k4 = f(x + h*k3, h);
                        x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
                    end
                end
                X(k+1,:) = x';
            end
            U(end) = U(end-1);
        end

        function P = paramSimulink(completo, controlador, x0, op)
            % Estructura P que leen los bloques de cubo.slx. Controladores disenados sobre el modelo sin friccion seca.
            arguments
                completo = true; controlador = 1; x0 = [5*Cubo.DEG; 0; 0; 0]
                op.sesgo = 0; op.ruido_std = 0; op.tau_patada = 0.5; op.t_patada = 1.5; op.dur_patada = 0.02
            end
            pd = Cubo.parametros(false);
            pid = Cubo.pidPolos(pd, 20, 0.7, 5); lqr = Cubo.lqrDiscreto(pd, [Cubo.DEG 0.5 300 10], Cubo.TS);
            P = Cubo.parametros(completo);
            extra = {'Ts', Cubo.TS; 'w_suave', Cubo.W_SUAVE; 'angulo_caida', Cubo.ANGULO_CAIDA; 'x0', x0(:);
                'controlador', controlador; 'Kp', pid.Kp; 'Ki', pid.Ki; 'Kd', pid.Kd; 'K', lqr.K};
            for f = [extra; fieldnames(op), struct2cell(op)]', P.(f{1}) = f{2}; end
        end

        function mdl = construirSimulink(archivo)
            % Construye y guarda el modelo por script: planta (motor, friccion, mecanica), sensor, PID, LQR, golpe y registro.
            [carpeta, mdl] = fileparts(archivo);
            if ~isfolder(carpeta), mkdir(carpeta); end
            if bdIsLoaded(mdl), close_system(mdl, 0); end
            new_system(mdl);
            set_param(mdl, 'Solver', 'ode4', 'FixedStep', num2str(Cubo.TS/Cubo.SUBPASOS), 'StopTime', '3', ...
                'ReturnWorkspaceOutputs', 'on', 'PreLoadFcn', 'P = Cubo.paramSimulink();');
            ts = {'SampleTime', 'P.Ts'};

            pl = Cubo.subsistema(mdl, 'Planta');
            Cubo.armar(Cubo.subsistema(pl, 'Motor'), ...
                {{'u','in'}, {'w','in'}, {'Suma','sum','Inputs','+--'}, {'InvL','gain','Gain','1/P.L'}, ...
                 {'Int_i','int','InitialCondition','P.x0(4)'}, {'R','gain','Gain','P.R'}, {'Ke','gain','Gain','P.K_t'}, ...
                 {'Kt','gain','Gain','P.K_t'}, {'tau_m','out'}, {'i','out'}}, ...
                {'u/1','Suma/1'; 'R/1','Suma/2'; 'Ke/1','Suma/3'; 'w/1','Ke/1'; 'Suma/1','InvL/1'; 'InvL/1','Int_i/1';
                 'Int_i/1','R/1'; 'Int_i/1','Kt/1'; 'Kt/1','tau_m/1'; 'Int_i/1','i/1'});
            Cubo.armar(Cubo.subsistema(pl, 'Friccion'), ...
                {{'w','in'}, {'Escala','gain','Gain','1/P.w_suave'}, {'Tanh','trig','Operator','tanh'}, ...
                 {'Coulomb','gain','Gain','P.tau_c'}, {'Viscosa','gain','Gain','P.b_w'}, {'Abs','abs'}, {'Prod','prod'}, ...
                 {'Arrastre','gain','Gain','P.c_d'}, {'Suma','sum','Inputs','+++'}, {'tau_f','out'}}, ...
                {'w/1','Escala/1'; 'Escala/1','Tanh/1'; 'Tanh/1','Coulomb/1'; 'Coulomb/1','Suma/1'; 'w/1','Viscosa/1';
                 'Viscosa/1','Suma/2'; 'w/1','Abs/1'; 'w/1','Prod/1'; 'Abs/1','Prod/2'; 'Prod/1','Arrastre/1';
                 'Arrastre/1','Suma/3'; 'Suma/1','tau_f/1'});
            Cubo.armar(Cubo.subsistema(pl, 'Mecanica'), ...
                {{'tau_m','in'}, {'tau_f','in'}, {'tau_d','in'}, {'Torques','sum','Inputs','+-++'}, ...
                 {'InvI','gain','Gain','1/P.I_barra'}, {'Int_dth','int','InitialCondition','P.x0(2)'}, ...
                 {'Int_th','int','InitialCondition','P.x0(1)'}, {'Sin','trig','Operator','sin'}, {'Grav','gain','Gain','P.M_grav'}, ...
                 {'Rueda','sum','Inputs','+-'}, {'InvIw','gain','Gain','1/P.I_rueda'}, {'Relativa','sum','Inputs','+-'}, ...
                 {'Int_w','int','InitialCondition','P.x0(3)'}, {'theta','out'}, {'theta_dot','out'}, {'w','out'}}, ...
                {'Grav/1','Torques/1'; 'tau_m/1','Torques/2'; 'tau_f/1','Torques/3'; 'tau_d/1','Torques/4';
                 'Torques/1','InvI/1'; 'InvI/1','Int_dth/1'; 'Int_dth/1','Int_th/1'; 'Int_th/1','Sin/1'; 'Sin/1','Grav/1';
                 'Int_th/1','theta/1'; 'Int_dth/1','theta_dot/1'; 'tau_m/1','Rueda/1'; 'tau_f/1','Rueda/2';
                 'Rueda/1','InvIw/1'; 'InvIw/1','Relativa/1'; 'InvI/1','Relativa/2'; 'Relativa/1','Int_w/1'; 'Int_w/1','w/1'});
            Cubo.armar(pl, ...
                {{'u','in'}, {'tau_d','in'}, {'Mux','mux','Inputs','4'}, {'x','out'}, {'AbsTheta','abs'}, ...
                 {'Caida','cmp','relop','>','const','P.angulo_caida'}, {'Detener','stop'}}, ...
                {'u/1','Motor/1'; 'Mecanica/3','Motor/2'; 'Mecanica/3','Friccion/1'; 'Motor/1','Mecanica/1';
                 'Friccion/1','Mecanica/2'; 'tau_d/1','Mecanica/3'; 'Mecanica/1','Mux/1'; 'Mecanica/2','Mux/2';
                 'Mecanica/3','Mux/3'; 'Motor/2','Mux/4'; 'Mux/1','x/1'; 'Mecanica/1','AbsTheta/1';
                 'AbsTheta/1','Caida/1'; 'Caida/1','Detener/1'});

            Cubo.armar(Cubo.subsistema(mdl, 'Sensor'), ...
                {{'x','in'}, {'Sesgo','cte','Value','[P.sesgo;0;0;0]'}, {'Ruido','rand','Mean','0','Variance','1','Seed','0', ts{:}}, ...
                 {'Escala','gain','Gain','[P.ruido_std;0;0;0]'}, {'Suma','sum','Inputs','+++'}, {'Muestreo','zoh', ts{:}}, {'y','out'}}, ...
                {'x/1','Suma/1'; 'Sesgo/1','Suma/2'; 'Ruido/1','Escala/1'; 'Escala/1','Suma/3'; 'Suma/1','Muestreo/1'; 'Muestreo/1','y/1'});
            Cubo.armar(Cubo.subsistema(mdl, 'PID'), ...
                {{'y','in'}, {'Separa','demux','Outputs','[1 1 2]'}, {'Libre','term'}, {'Ts','gain','Gain','P.Ts'}, ...
                 {'Candidato','sum','Inputs','++'}, {'Integral','delay','InitialCondition','0', ts{:}}, ...
                 {'Kp','gain','Gain','P.Kp'}, {'Ki','gain','Gain','P.Ki'}, {'Kd','gain','Gain','P.Kd'}, ...
                 {'Torque','sum','Inputs','+++'}, {'AVoltaje','gain','Gain','P.R/P.K_t'}, {'u','out'}, {'AbsU','abs'}, ...
                 {'Vmax','cte','Value','P.V_max'}, {'NoSatura','rel','Operator','<'}, {'ADouble','conv','OutDataTypeStr','double'}, ...
                 {'Habilita','prod'}, {'Nueva','sum','Inputs','++'}}, ...
                {'y/1','Separa/1'; 'Separa/3','Libre/1'; 'Separa/1','Ts/1'; 'Ts/1','Candidato/1'; 'Integral/1','Candidato/2';
                 'Separa/1','Kp/1'; 'Candidato/1','Ki/1'; 'Separa/2','Kd/1'; 'Kp/1','Torque/1'; 'Ki/1','Torque/2';
                 'Kd/1','Torque/3'; 'Torque/1','AVoltaje/1'; 'AVoltaje/1','u/1'; 'AVoltaje/1','AbsU/1'; 'AbsU/1','NoSatura/1';
                 'Vmax/1','NoSatura/2'; 'NoSatura/1','ADouble/1'; 'ADouble/1','Habilita/1'; 'Ts/1','Habilita/2';
                 'Habilita/1','Nueva/1'; 'Integral/1','Nueva/2'; 'Nueva/1','Integral/1'});
            Cubo.armar(Cubo.subsistema(mdl, 'LQR'), ...
                {{'y','in'}, {'K','gain','Gain','-P.K','Multiplication','Matrix(K*u)'}, {'u','out'}}, {'y/1','K/1'; 'K/1','u/1'});
            Cubo.armar(mdl, ...
                {{'Seleccion','cte','Value','P.controlador'}, {'Controlador','mport','Inputs','2'}, ...
                 {'Saturacion','sat','UpperLimit','P.V_max','LowerLimit','-P.V_max'}, ...
                 {'GolpeInicio','step','Time','P.t_patada','Before','0','After','P.tau_patada'}, ...
                 {'GolpeFin','step','Time','P.t_patada + P.dur_patada','Before','0','After','-P.tau_patada'}, ...
                 {'Golpe','sum','Inputs','++'}, {'RegistroX','tows','VariableName','x_sim','SaveFormat','Array', ts{:}}, ...
                 {'RegistroU','tows','VariableName','u_sim','SaveFormat','Array', ts{:}}}, ...
                {'Planta/1','Sensor/1'; 'Sensor/1','PID/1'; 'Sensor/1','LQR/1'; 'Seleccion/1','Controlador/1';
                 'PID/1','Controlador/2'; 'LQR/1','Controlador/3'; 'Controlador/1','Saturacion/1'; 'Saturacion/1','Planta/1';
                 'GolpeInicio/1','Golpe/1'; 'GolpeFin/1','Golpe/2'; 'Golpe/1','Planta/2'; 'Planta/1','RegistroX/1';
                 'Saturacion/1','RegistroU/1'});
            save_system(mdl, archivo);
        end

        function ruta = subsistema(padre, nombre)
            % Crea un subsistema vacio dentro de padre y devuelve su ruta.
            ruta = [padre '/' nombre];
            add_block('simulink/Ports & Subsystems/Subsystem', ruta);
            Simulink.SubSystem.deleteContents(ruta);
        end

        function armar(ruta, bloques, lineas)
            % Agrega bloques {nombre, tipo, parametros...} y lineas {'origen/puerto', 'destino/puerto'}; luego ordena el diagrama.
            lib = struct('in','simulink/Sources/In1', 'out','simulink/Sinks/Out1', 'gain','simulink/Math Operations/Gain', ...
                'sum','simulink/Math Operations/Sum', 'prod','simulink/Math Operations/Product', 'abs','simulink/Math Operations/Abs', ...
                'trig','simulink/Math Operations/Trigonometric Function', 'int','simulink/Continuous/Integrator', ...
                'mux','simulink/Signal Routing/Mux', 'demux','simulink/Signal Routing/Demux', 'mport','simulink/Signal Routing/Multiport Switch', ...
                'cte','simulink/Sources/Constant', 'step','simulink/Sources/Step', 'rand','simulink/Sources/Random Number', ...
                'tows','simulink/Sinks/To Workspace', 'stop','simulink/Sinks/Stop Simulation', 'term','simulink/Sinks/Terminator', ...
                'zoh','simulink/Discrete/Zero-Order Hold', 'delay','simulink/Discrete/Unit Delay', 'sat','simulink/Discontinuities/Saturation', ...
                'rel','simulink/Logic and Bit Operations/Relational Operator', 'cmp','simulink/Logic and Bit Operations/Compare To Constant', ...
                'conv','simulink/Signal Attributes/Data Type Conversion');
            for k = 1:numel(bloques)
                b = bloques{k};
                add_block(lib.(b{2}), [ruta '/' b{1}], b{3:end});
            end
            for k = 1:size(lineas, 1), add_line(ruta, lineas{k,1}, lineas{k,2}, 'autorouting', 'smart'); end
            Simulink.BlockDiagram.arrangeSystem(ruta);
        end

        function c = casos()
            % Casos de validacion de python/cubo.py (exportar_validacion): planta completa, controlador (1 PID, 2 LQR), theta0 [grados], t_final, golpe, sesgo [grados].
            c = cell2struct({'a1_pid' false 1 5 3 true 0; 'a2_pid' true 1 5 3 true 0; 'a2_lqr' true 2 5 3 true 0;
                'sesgo_pid' true 1 0 20 false 1; 'sesgo_lqr' true 2 0 20 false 1}, ...
                {'nombre', 'completo', 'ctrl', 'theta0', 't_final', 'golpe', 'sesgo'}, 2);
        end

        function [t, X, U] = simularCaso(cs, P, fuente, mdl)
            % Ejecuta un caso de validacion en MATLAB ('matlab') o en Simulink ('simulink') con la misma estructura P.
            if strcmp(fuente, 'simulink')
                in = Simulink.SimulationInput(mdl).setVariable('P', P).setModelParameter('StopTime', num2str(cs.t_final));
                out = sim(in);
                X = out.x_sim; U = out.u_sim; t = (0:size(X, 1) - 1)'*P.Ts;
                return
            end
            if P.controlador == 1, c = struct('tipo', 'pid', 'Kp', P.Kp, 'Ki', P.Ki, 'Kd', P.Kd);
            else, c = struct('tipo', 'lqr', 'K', P.K); end
            golpe = @(t) P.tau_patada*(t >= P.t_patada && t < P.t_patada + P.dur_patada);
            [t, X, U] = Cubo.simular(P, c, P.x0, cs.t_final, tau_d=golpe, sesgo=P.sesgo);
        end

        function T = validar()
            % Compara Python, MATLAB y Simulink caso a caso y los valores lineales; escribe resultados/validacion.csv y una figura.
            raiz = fileparts(fileparts(mfilename('fullpath')));
            res = fullfile(raiz, 'resultados');
            py = readtable(fullfile(res, 'validacion_python.csv'), 'TextType', 'string');
            mdl = Cubo.construirSimulink(fullfile(raiz, 'simulink', 'cubo.slx'));
            filas = {}; tray = struct();
            for cs = Cubo.casos()'
                P = Cubo.paramSimulink(cs.completo, cs.ctrl, [cs.theta0*Cubo.DEG; 0; 0; 0], ...
                    sesgo=cs.sesgo*Cubo.DEG, tau_patada=0.5*cs.golpe);
                r = py(py.caso == cs.nombre, :);
                ref = [r.theta r.theta_dot r.w r.i]; caida = @(t, X) min([t(abs(X(:,1)) > Cubo.ANGULO_CAIDA); NaN]);
                filas(end+1,:) = {cs.nombre, "python", 0, 0, 0, 0, caida(r.t, ref)}; %#ok<AGROW>
                for fuente = ["matlab", "simulink"]
                    [t, X, U] = Cubo.simularCaso(cs, P, fuente, mdl);
                    n = min(numel(t), height(r)) - 1;
                    e = max(abs(X(1:n,:) - ref(1:n,:)), [], 1);
                    t_caida = caida(t, X);
                    if t(end) < cs.t_final - P.Ts, t_caida = t(end); end   % Simulink se detiene al cruzar 45 grados
                    filas(end+1,:) = {cs.nombre, fuente, e(1)/Cubo.DEG, e(3)/Cubo.RPM, e(4), ...
                        max(abs(U(1:n) - r.u(1:n))), t_caida}; %#ok<AGROW>
                    tray.(cs.nombre).(fuente) = {t, X};
                end
                tray.(cs.nombre).python = {r.t, ref};
            end
            T = cell2table(filas, 'VariableNames', {'caso', 'fuente', 'err_theta_deg', 'err_w_rpm', 'err_i_A', 'err_u_V', 't_caida_s'});
            T.fuente = string(T.fuente); T.caso = string(T.caso);
            lin = readtable(fullfile(res, 'lineal_python.csv'), 'TextType', 'string');
            p1 = Cubo.parametros(false); [A, ~] = Cubo.linealizar(p1); P = Cubo.paramSimulink(false);
            mat = [reshape(A', 1, []), P.K, P.Kp, P.Ki, P.Kd]';
            sys = Cubo.linealizarSimulink(mdl); polos = @(M) sortrows([real(M) imag(M)]);
            err_polos = @(M) max(abs(polos(eig(M)) - polos(eig(A))), [], 'all')/max(abs(eig(A)));
            T = [T; {"lineal", "matlab", max(abs(mat - lin.valor)./max(abs(lin.valor), 1e-12)), NaN, NaN, NaN, NaN};
                {"linearize", "simulink", err_polos(sys.A), NaN, NaN, NaN, NaN}];
            writetable(T, fullfile(res, 'validacion.csv'));
            e = Cubo.estabilidad(p1, Cubo.pidPolos(p1, 20, 0.7, 5));
            writetable(table(["margen_ganancia_dB"; "margen_fase_deg"; "cruce_ganancia_rad_s"], [e.Gm_dB; e.Pm_deg; e.Wcp], ...
                'VariableNames', {'magnitud', 'valor'}), fullfile(res, 'margenes_matlab.csv'));
            Cubo.figuraValidacion(tray, fullfile(raiz, 'informe', 'figuras', 'fig_validacion.png'));
            Cubo.imagenesSimulink(mdl, fullfile(raiz, 'informe', 'figuras'));
        end

        function figuraValidacion(tray, archivo)
            % Superpone theta (caso LQR con golpe) y velocidad de rueda (PID con sesgo) de las tres implementaciones.
            f = figure('Visible', 'off', 'Position', [0 0 900 330]); theme(f, 'light');
            paneles = {'a2_lqr', 1, 1/Cubo.DEG, '\theta [°]'; 'sesgo_pid', 3, 1/Cubo.RPM, '\omega_w [rpm]'};
            estilos = {'python', '-', 'Python'; 'matlab', '--', 'MATLAB'; 'simulink', ':', 'Simulink'};
            for k = 1:2
                subplot(1, 2, k); hold on; grid on;
                for s = estilos'
                    d = tray.(paneles{k,1}).(s{1});
                    plot(d{1}, d{2}(:, paneles{k,2})*paneles{k,3}, s{2}, 'LineWidth', 1.3, 'DisplayName', s{3});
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
