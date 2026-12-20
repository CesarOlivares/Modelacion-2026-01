classdef DisenoPID
    % Compara la asignacion de polos con una busqueda no lineal sobre los mismos ensayos.

    properties (Constant)
        PESO_RELATIVO = 0.10   % VRMS aporta un decimo del ITAE en el diseno de referencia.
        MAX_EVALUACIONES = 100 % Cada vertice del simplex exige dos simulaciones completas.
    end

    methods (Static)
        function generar()
            % Permite ejecutar la parte costosa en paralelo con la identificacion.
            carpeta = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'resultados');
            if ~isfolder(carpeta), mkdir(carpeta); end
            writetable(DisenoPID.optimizar(), fullfile(carpeta, 'control_optimizacion.csv'));
        end

        function resultado = optimizar()
            % Busca factores positivos para Kp, Ki y Kd sin cambiar el PID de los otros ensayos.
            p = Cubo.parametros();
            inicial = Cubo.pidPolos(p);
            base = DisenoPID.evaluar(p, inicial);
            peso = DisenoPID.PESO_RELATIVO*mean(base.itae)/mean(base.vrms_V);
            objetivo = @(v) DisenoPID.costo( ...
                DisenoPID.evaluar(p, DisenoPID.escalar(inicial, v)), p, peso);
            opciones = optimset('Display','off','MaxFunEvals',DisenoPID.MAX_EVALUACIONES, ...
                'TolX',5e-3,'TolFun',1e-5);
            [v, ~, estado, salida] = fminsearch(objetivo, ones(1,3), opciones);
            candidato = DisenoPID.escalar(inicial, v);
            ajuste = DisenoPID.evaluar(p, candidato);
            resultado = [DisenoPID.fila("polos", inicial, base); ...
                         DisenoPID.fila("fminsearch", candidato, ajuste)];
            resultado.peso_VRMS = repmat(peso, 2, 1);
            resultado.costo = [DisenoPID.costo(base, p, peso); DisenoPID.costo(ajuste, p, peso)];
            resultado.evaluaciones = [1; salida.funcCount];
            resultado.estado = ["referencia"; string(estado)];
        end

        function d = evaluar(p, c)
            % Emplea el simulador comun con sensores ideales para aislar la sintonia del ruido.
            golpe = @(t) Cubo.TORQUE_GOLPE_NM*(t >= Cubo.INICIO_GOLPE_S && ...
                t < Cubo.INICIO_GOLPE_S + Cubo.DURACION_GOLPE_S);
            x0 = [Cubo.INCLINACION_RAD; 0; 0; 0];
            ensayos = [Cubo.escenario(x0, Cubo.DURACION_S), ...
                       Cubo.escenario(x0, Cubo.DURACION_S, tau_d=golpe)];
            for j = 1:numel(ensayos)
                [t, X, U] = Cubo.simular(p, c, ensayos(j));
                d.itae(j) = sum(t.*abs(X(:,1)))*Cubo.TS;
                d.vrms_V(j) = sqrt(mean(U.^2));
                d.pico_A(j) = max(abs(X(:,4)));
                d.caida(j) = any(abs(X(:,1)) >= Cubo.ANGULO_CAIDA);
                d.en_limite_pct(j) = 100*mean(abs(X(:,4)) >= 0.99*p.I_max_A);
            end
            % En E2 el pico inicial puede ocultar el esfuerzo exigido por la perturbacion.
            d.pico_golpe_A = max(abs(X(t >= Cubo.INICIO_GOLPE_S,4)));
        end

        function valor = costo(d, p, peso)
            % Una caida o un pico fuera de la tolerancia numerica descarta el candidato completo.
            valor = mean(d.itae) + peso*mean(d.vrms_V);
            if any(d.caida) || any(d.pico_A > p.I_max_A + 1e-9) || ~isfinite(valor)
                valor = Inf;
            end
        end
    end

    methods (Static, Access=private)
        function c = escalar(c, v)
            % Coordenadas logaritmicas para que un paso del simplex sea un cambio relativo.
            factores = exp(v - 1);
            c.Kp = c.Kp*factores(1);
            c.Ki = c.Ki*factores(2);
            c.Kd = c.Kd*factores(3);
        end

        function T = fila(metodo, c, d)
            % Separa E1 de E2 para que el promedio no oculte un mal rechazo del golpe.
            T = table(metodo, c.Kp, c.Ki, c.Kd, d.itae(1), d.itae(2), d.vrms_V(1), d.vrms_V(2), ...
                d.pico_A(1), d.pico_A(2), d.en_limite_pct(1), d.en_limite_pct(2), ...
                'VariableNames', {'metodo','Kp','Ki','Kd','ITAE_E1','ITAE_E2', ...
                'VRMS_E1_V','VRMS_E2_V','pico_E1_A','pico_E2_A','en_limite_E1_pct','en_limite_E2_pct'});
        end
    end
end
