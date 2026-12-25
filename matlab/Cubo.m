classdef Cubo
    % Modelo y control para comprobar la referencia de Python en MATLAB.
    % Estado [theta; theta_dot; w; i] y entrada de voltaje en unidades SI.

    properties (Constant)
        % ESCON 50/5 y EC 45 flat 251601, ver docs/fuentes.md.
        ALIMENTACION_V = 24
        FACTOR_SALIDA_ESCON = 0.98
        I_NOMINAL_MOTOR_A = 2.36   % Referencia termica para comparar la corriente RMS.
        G = 9.81
        TS = 2e-3              % periodo de muestreo del controlador [s]
        SUBPASOS = 10          % pasos RK4 por periodo: h = 0,2 ms, bajo L/R = 0,59 ms
        ANGULO_CAIDA = pi/4    % a 45 grados el cubo apoya una cara y el modelo deja de valer
        W_SUAVE = 0.1          % rad/s, regularizacion tanh del signo en la friccion de Coulomb
        DEG = pi/180
        RPM = 2*pi/60
        PIVOTE_ROUTH = 1e-12   % epsilon positivo para sustituir el pivote cero
        POLOS_PID = [20 0.7 5] % frecuencia natural, amortiguamiento y rapidez del polo real del A1
        INCLINACION_RAD = 5*pi/180   % Condicion inicial comun a E1 y E2.
        DURACION_S = 3               % Incluye recuperacion tras el golpe.
        I_PICO_A = 15                % ESCON, limite de pico de hardware.
        MAXIMO_INTEGRAL_RAD = 30     % Un segundo de giro residual a 30 rad/s.
        W_DISENO = 1                 % Pendiente efectiva de Coulomb en la banda de giro lento.
        KW = 1.5e-4                  % Lazo de rueda de aproximadamente 1 rad/s.
        MAXIMOS_ESTADO = [pi/180 0.5 300 Cubo.I_PICO_A] % escalas de Bryson de theta, theta_dot, w e i
        TORQUE_GOLPE_NM = 0.5  % impulso lateral de 0,01 N m s tras la recuperacion inicial
        INICIO_GOLPE_S = 1.5
        DURACION_GOLPE_S = 0.02
    end

    methods (Static)
        function p = parametros(completo)
            % Parametros fisicos (Bobrow 2020 Tab. I y II; maxon EC 45 flat 251601).
            % El A1 conserva solo la componente viscosa.
            if nargin < 1, completo = true; end
            p = struct('lado', 0.15, 'm_cubo', 0.70, 'm_rueda', 0.15, 'I_cubo', 3.75e-3, ...
                'I_rueda', 1.25e-4, ...
                'tau_c', 2.46e-3, 'b_w', 1.06e-5, 'c_d', 1.70e-8, ...
                'R', 0.978, 'L', 0.573e-3, 'K_t', 33.5e-3, ...
                'V_max', Cubo.FACTOR_SALIDA_ESCON*Cubo.ALIMENTACION_V);
            p.w_suave = Cubo.W_SUAVE;
            p.I_max_A = Cubo.I_PICO_A;  % Pico durante menos de 20 s, ESCON 50/5, sec. 2.1.
            if ~completo
                p.tau_c = 0;
                p.c_d = 0;
                p.V_max = Cubo.ALIMENTACION_V;
                p.I_max_A = Inf;
            end
            p.d = p.lado*sqrt(2)/2;
            p.M_lateral = 0;
            p.M_grav = (p.m_cubo + p.m_rueda)*Cubo.G*p.d;
            p.I_barra = p.I_cubo + (p.m_cubo + p.m_rueda)*p.d^2;
        end

        function tau = friccion(w, p)
            % Friccion de la rueda: Coulomb regularizado + viscoso + arrastre (Bobrow, ec. 36).
            tau = p.tau_c*tanh(w/p.w_suave) + p.b_w*w + p.c_d*w.*abs(w);
        end

        function u = actuador(orden, w, p)
            % Limita la caida resistiva antes de aplicar la tension disponible del puente.
            fem = p.K_t*w;
            margen = p.R*p.I_max_A;
            u = min(max(orden, fem - margen), fem + margen);
            u = min(max(u, -p.V_max), p.V_max);
        end

        function w = velocidadVacio(p)
            % Con el cuerpo bloqueado el motor acelera solo la inercia de la rueda.
            motor = @(t,x) [(p.K_t*x(2)-Cubo.friccion(x(1),p))/p.I_rueda; ...
                (Cubo.actuador(p.V_max,x(1),p)-p.R*x(2)-p.K_t*x(1))/p.L];
            [~, estados] = ode15s(motor,[0 2],[0;0],odeset('RelTol',1e-9,'AbsTol',1e-11));
            w = estados(end,1);
        end

        function theta = anguloEstatico(p)
            % Igualdad instantanea de torques en reposo, sin garantizar recuperacion dinamica.
            corriente = min(p.I_max_A, p.V_max/p.R);
            theta = asin(min(1, p.K_t*corriente/p.M_grav));
        end

        function rms_A = corrienteRMS(X)
            % Incluye una sola muestra de caida para no repetir su corriente en la cola congelada.
            fin = find(abs(X(:,1)) >= Cubo.ANGULO_CAIDA, 1);
            if isempty(fin), fin = size(X, 1); end
            rms_A = sqrt(mean(X(1:fin,4).^2));
        end

        function dx = derivadas(x, u, p, tau_d)
            % Ecuaciones de Euler-Lagrange del cubo con rueda y motor. Cada columna es un estado.
            if nargin < 4, tau_d = 0; end
            u = Cubo.actuador(u, x(3,:), p);
            tau_m = p.K_t*x(4,:); tau_f = Cubo.friccion(x(3,:), p);
            gravedad = p.M_grav*sin(x(1,:)) + p.M_lateral*cos(x(1,:));
            theta_dd = (gravedad - tau_m + tau_f + tau_d)/p.I_barra;
            dx = [x(2,:); theta_dd; (tau_m - tau_f)/p.I_rueda - theta_dd;
                  (u - p.R*x(4,:) - p.K_t*x(3,:))/p.L];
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
                piv = T(f-1, 1); if piv == 0, piv = Cubo.PIVOTE_ROUTH; end
                T(f, 1:m) = (piv*T(f-2, 2:m+1) - T(f-2, 1)*T(f-1, 2:m+1))/piv;
            end
            c = T(:, 1);
        end

        function c = pidPolos(p, polos)
            % PID reducido: I s^3 + Kd s^2 + (Kp - Mg) s + Ki = I (s + p3)(s^2 + 2 zeta wn s + wn^2).
            if nargin < 2, polos = Cubo.POLOS_PID; end
            wn = polos(1); zeta = polos(2); p3 = polos(3);
            I = p.I_barra;
            c = struct('tipo', 'pid', 'Kp', p.M_grav + I*(wn^2 + 2*zeta*wn*p3), ...
                'Ki', I*p3*wn^2, 'Kd', I*(p3 + 2*zeta*wn));
        end

        function c = pidRueda(p)
            % Inclina la referencia contra el giro para descargar momento con la gravedad.
            c = Cubo.pidPolos(p);
            c.tipo = 'rueda';
            c.Kw = Cubo.KW;
        end

        function Acl = lazoCerradoPID(A, B, c, p)
            % Lazo cerrado lineal con la integral de theta como quinto estado; u = (R/K_t) tau.
            k = p.R/p.K_t;
            Acl = [A + B*k*[c.Kp c.Kd 0 0], B*k*c.Ki; 1 0 0 0 0];
        end

        function [c, Ad, Bd] = lqrDiscreto(p, maximos, Ts)
            % LQR discreto (dlqr) con pesos de Bryson: Q = diag(1/x_max^2), R = 1/V_max^2.
            if nargin < 2, maximos = Cubo.MAXIMOS_ESTADO; end
            if nargin < 3, Ts = Cubo.TS; end
            p.w_suave = Cubo.W_DISENO;
            [A, B] = Cubo.linealizar(p); [Ad, Bd] = Cubo.discretizar(A, B, Ts);
            c = struct('tipo', 'lqr', 'K', dlqr(Ad, Bd, diag(1./maximos(:).^2), 1/p.V_max^2));
        end

        function [c, Aa, Ba] = lqiDiscreto(p)
            % Integra giro, no inclinacion: un sesgo de IMU no debe imponer una inclinacion real.
            [~, Ad, Bd] = Cubo.lqrDiscreto(p);
            Aa = [Ad zeros(4,1); 0 0 Cubo.TS 0 1];
            Ba = [Bd;0];
            escalas = [Cubo.MAXIMOS_ESTADO Cubo.MAXIMO_INTEGRAL_RAD];
            c = struct('tipo','lqi','K',dlqr(Aa, Ba, diag(1./escalas.^2), 1/p.V_max^2));
        end

        function r = estabilidad(p, c)
            % Polos, Routh y margenes del lazo L(s) = -C(s) G(s) con G = theta/u y el PID en voltaje.
            [A, B] = Cubo.linealizar(p);
            G = ss(A, B, [1 0 0 0], 0);
            % El cero de G en el origen cancela el integrador solo en la transferencia.
            % Usar el cociente exacto evita un cruce espurio por redondeo cerca de DC.
            numerador = p.R/(p.I_barra*p.L)*[c.Kd c.Kp c.Ki];
            lazo = tf(numerador, poly(A));
            [~, Pm, ~, Wcp] = margin(lazo);
            % En el A1 la perdida de estabilidad por reducir la ganancia ocurre en s = 0.
            Gm = -1/dcgain(lazo);
            Acl = Cubo.lazoCerradoPID(A, B, c, p);
            r = struct('polos_la', eig(A), 'polos_lc', eig(Acl), 'routh_la', Cubo.routh(poly(A)), ...
                'routh_lc', Cubo.routh(poly(Acl)), 'Gm_dB', 20*log10(Gm), 'Pm_deg', Pm, 'Wcp', Wcp, ...
                'zpk_G', zpk(G), 'L', lazo);
        end

        function [u, integral] = ley(c, y, integral, p)
            % PID con derivada del giroscopio e integracion condicional (antienrollamiento).
            if strcmp(c.tipo, 'pid') || strcmp(c.tipo, 'rueda')
                error = y(1);
                if strcmp(c.tipo, 'rueda'), error = error + c.Kw*y(3); end
                candidato = integral + error*Cubo.TS;
                u = p.R/p.K_t*(c.Kp*error + c.Ki*candidato + c.Kd*y(2));
                if abs(u) < p.V_max && abs(u - p.K_t*y(3)) < p.R*p.I_max_A
                    integral = candidato;
                end
            elseif strcmp(c.tipo, 'lqi')
                u = -c.K*[y; integral];
                integral = integral + Cubo.TS*y(3);
            else
                u = -c.K*y;
            end
        end

        function escenario = escenario(x0, duracion_s, op)
            % Un ensayo comparte condiciones iniciales y perturbaciones entre los reguladores.
            arguments
                x0
                duracion_s
                op.tau_d = @(t) 0
                op.sesgo = 0
                op.errores = []
                op.retardo = 0
            end
            escenario = struct('x0', x0(:), 'duracion_s', duracion_s, 'tau_d', op.tau_d, ...
                'sesgo', op.sesgo, 'errores', op.errores, 'retardo', op.retardo);
        end

        function [t, X, U] = simular(p, c, ensayo)
            % Retiene la orden entre muestras y congela el estado al apoyar una cara.
            Ts = Cubo.TS; h = Ts/Cubo.SUBPASOS; pasos = round(ensayo.duracion_s/Ts);
            t = (0:pasos)'*Ts; X = zeros(pasos + 1, 4); U = zeros(pasos + 1, 1);
            cola = zeros(ensayo.retardo+1,1);
            x = ensayo.x0; X(1,:) = x'; integral = 0;
            for k = 1:pasos
                y = x; y(1) = y(1) + ensayo.sesgo;
                if ~isempty(ensayo.errores)
                    y = Sensores.medir(y, ensayo.errores(k,:)');
                end
                [orden, integral] = Cubo.ley(c, y, integral, p);
                if ensayo.retardo > 0
                    cola = [cola(2:end); orden];
                    orden = cola(1);
                end
                U(k) = Cubo.actuador(orden, x(3), p);
                if abs(x(1)) <= Cubo.ANGULO_CAIDA
                    for j = 0:Cubo.SUBPASOS - 1
                        f = @(xx, s) Cubo.derivadas(xx, orden, p, ensayo.tau_d(t(k) + j*h + s));
                        k1 = f(x, 0);
                        k2 = f(x + h/2*k1, h/2);
                        k3 = f(x + h/2*k2, h/2);
                        k4 = f(x + h*k3, h);
                        x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
                    end
                end
                X(k+1,:) = x';
            end
            if pasos > 0, U(end) = U(end-1); end
        end

        function P = paramSimulink(completo, controlador, x0, op)
            % El modelo comparte ganancias con las simulaciones directas de MATLAB.
            arguments
                completo = true; controlador = 1; x0 = [Cubo.INCLINACION_RAD; 0; 0; 0]
                op.sesgo = 0; op.retardo = 0; op.sensores = false
                op.errores = [0 zeros(1,4); Cubo.TS zeros(1,4)]
                op.tau_patada = Cubo.TORQUE_GOLPE_NM
                op.t_patada = Cubo.INICIO_GOLPE_S; op.dur_patada = Cubo.DURACION_GOLPE_S
                op.periodo_golpe = 1; op.delta_cm = 0
            end
            pd = Cubo.parametros(false);
            pid = Cubo.pidPolos(pd);
            lqr = Cubo.lqrDiscreto(Cubo.parametros());
            lqi = Cubo.lqiDiscreto(Cubo.parametros());
            P = Cubo.parametros(completo);
            masa = P.m_cubo + P.m_rueda;
            P.M_lateral = masa*Cubo.G*op.delta_cm;
            P.I_barra = P.I_barra + masa*op.delta_cm^2;
            extra = {'Ts', Cubo.TS; 'angulo_caida', Cubo.ANGULO_CAIDA; 'x0', x0(:);
                'controlador', controlador; 'Kp', pid.Kp; 'Ki', pid.Ki; 'Kd', pid.Kd; 'K', lqr.K;
                'K_lqi', lqi.K; 'Kw', Cubo.KW; 'paso_w', Sensores.PASO_W; 'paso_i', Sensores.PASO_I};
            for f = [extra; fieldnames(op), struct2cell(op)]', P.(f{1}) = f{2}; end
        end
    end
end
