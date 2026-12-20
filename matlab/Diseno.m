classdef Diseno
    % Compara la estabilidad interna y el lazo de retorno de los controladores de Python y MATLAB.

    properties (Constant)
        RPM_TRABAJO = [0 1000]   % Reposo y rodadura fuera de la transicion de Coulomb.
        TOL_POLO = 1e-8          % Distingue un polo unitario de la deriva por redondeo de eig.
    end

    methods (Static)
        function generar()
            % Compara los reguladores instalados sin sustituir las ganancias por las de fminsearch.
            carpeta = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'resultados');
            if ~isfolder(carpeta), mkdir(carpeta); end
            p = Cubo.parametros();
            reguladores = {Cubo.pidPolos(p), Cubo.pidRueda(p), Cubo.lqrDiscreto(p), Cubo.lqiDiscreto(p)};
            filas = cell(numel(reguladores), numel(Diseno.RPM_TRABAJO));
            ganancias = cell(numel(reguladores),1);
            for j = 1:numel(reguladores)
                c = reguladores{j};
                ganancias{j} = Diseno.ganancias(c, p);
                for k = 1:numel(Diseno.RPM_TRABAJO)
                    filas{j,k} = Diseno.margenes(c, p, Diseno.RPM_TRABAJO(k));
                end
            end
            nominal = vertcat(filas{:});
            % Separa la estabilidad en el modelo de Riccati de la prediccion con friccion nominal.
            p.w_suave = Cubo.W_DISENO;
            sintonia = [Diseno.margenes(reguladores{3}, p, 0); Diseno.margenes(reguladores{4}, p, 0)];
            nominal.modelo = repmat("nominal", height(nominal), 1);
            sintonia.modelo = repmat("diseno", height(sintonia), 1);
            writetable(vertcat(ganancias{:}), fullfile(carpeta, 'control_ganancias.csv'));
            writetable([nominal; sintonia], fullfile(carpeta, 'control_margenes.csv'));
        end

        function [L, cerrado] = retorno(Ad, Bd, c)
            % Abre el lazo en la tension. Cierra con u = -K*[x;z] y actualiza la memoria digital.
            [K, memoria] = Diseno.leyLocal(c);
            if isempty(memoria)
                A = Ad;
                B = Bd;
            else
                A = [Ad zeros(4,1); memoria];
                B = [Bd; 0];
            end
            cerrado = A - B*K;
            L = ss(A, B, K, 0, Cubo.TS);
            if strcmp(c.tipo,'pid')
                % El integrador cancela el cero en z=1 solo en la transferencia escalar de retorno.
                % El lema del determinante da 1+L = det(zI-Acl)/det(zI-A).
                polos = eig(cerrado);
                [~, libre] = min(abs(polos-1));
                polos(libre) = [];
                den = poly(Ad);
                L = tf(real(poly(polos)) - den, den, Cubo.TS);
            end
        end

        function estado = clasificar(A)
            % Una raiz en el circulo unitario solo permite estabilidad marginal si es semisimple.
            polos = eig(A);
            tol = Diseno.TOL_POLO;
            if any(abs(polos) > 1 + tol)
                estado = "inestable";
                return
            end
            unitarios = polos(abs(abs(polos)-1) <= tol);
            estado = "asintotica";
            for z = unitarios.'
                estado = "marginal";
                multiplicidad = nnz(abs(polos-z) <= tol);
                if size(A,1) - rank(A-z*eye(size(A)),tol) < multiplicidad
                    estado = "inestable";
                    return
                end
            end
        end

        function fila = margenes(c, p, rpm)
            % Compara perturbaciones locales alrededor de una referencia de giro ya compensada.
            [A, B] = Linealizacion.jacobiano(p, rpm*Cubo.RPM);
            [Ad, Bd] = Cubo.discretizar(A, B, Cubo.TS);
            [L, cerrado] = Diseno.retorno(Ad, Bd, c);
            polos = eig(cerrado);
            estado = Diseno.clasificar(cerrado);
            m = allmargin(L);
            cruces = 20*log10(m.GainMargin(m.GainMargin > 0));
            cruces = cruces(:).';
            inferior = max([-Inf, cruces(cruces < 0)]);
            superior = min([Inf, cruces(cruces >= 0)]);
            mg = Diseno.masCercano(cruces);
            mf = Diseno.masCercano(m.PhaseMargin);
            [retardo, Ms] = Diseno.reserva(L, m, estado);
            fila = table(string(c.tipo), rpm, p.w_suave, estado, max(abs(polos)), ...
                join(compose("%.12g%+.12gi", real(polos), imag(polos)), " "), ...
                mg, inferior, superior, mf, retardo, Ms, 'VariableNames', ...
                {'controlador','rpm','w_suave_rad_s','clasificacion','radio','polos_z','MG_dB', ...
                 'MG_inferior_dB', ...
                 'MG_superior_dB','MF_deg','retardo_s','Ms'});
        end
    end

    methods (Static, Access=private)
        function [K, memoria] = leyLocal(c)
            % Evalua la ley real sobre la base canonica dentro de la zona sin saturacion.
            % Incluye en K la integral candidata del PID y evita duplicar la sintonia en el analisis.
            p = Cubo.parametros();
            n = 4 + ~strcmp(c.tipo,'lqr');
            base = 1e-6*eye(5);
            K = zeros(1,n);
            memoria = zeros(n-4,n);
            for j = 1:n
                [orden, z] = Cubo.ley(c, base(1:4,j), base(5,j), p);
                K(j) = -orden/base(j,j);
                if n == 5, memoria(j) = z/base(j,j); end
            end
        end

        function limite = masCercano(valores)
            % Conserva el signo del cruce mas cercano y distingue la ausencia de cruces.
            limite = Inf;
            if ~isempty(valores)
                [~, indice] = min(abs(valores));
                limite = valores(indice);
            end
        end

        function [retardo, Ms] = reserva(L, m, estado)
            % En un lazo inestable los cruces de Bode no constituyen reservas de estabilidad.
            if estado == "inestable"
                retardo = 0;
                Ms = Inf;
                return
            end
            % Un retardo puro resta omega*tau radianes en cada cruce de ganancia unitaria.
            cruces = m.PMFrequency > 0;
            retardos = deg2rad(mod(m.PhaseMargin(cruces),360))./m.PMFrequency(cruces);
            retardo = min([Inf, retardos(:)']);
            Ms = norm(feedback(1,L), Inf);
        end

        function fila = ganancias(c, p)
            % La misma prueba E2 no lineal da el esfuerzo con la sintonia nominal de cada controlador.
            if isfield(c,'Kp')
                k = [c.Kp c.Ki c.Kd];
                nombres = "Kp Ki Kd";
                criterio = "asignacion de polos";
                if strcmp(c.tipo,'rueda')
                    k = [k c.Kw];
                    nombres = nombres + " Kw";
                    criterio = criterio + " y lazo P de rueda";
                end
            else
                k = c.K;
                nombres = "theta theta_dot w i";
                if numel(k) == 5, nombres = nombres + " integral_w"; end
                criterio = "Bryson y Riccati discreto";
            end
            d = DisenoPID.evaluar(p, c);
            fila = table(string(c.tipo), criterio, nombres, join(compose("%.16g", k(:)), " "), ...
                d.pico_A(1), d.pico_A(2), d.pico_golpe_A, d.caida(1), d.caida(2), 'VariableNames', ...
                {'controlador','criterio','orden','ganancias','pico_E1_A','pico_E2_A', ...
                'pico_postgolpe_A','caida_E1','caida_E2'});
        end
    end
end
