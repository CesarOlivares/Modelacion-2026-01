classdef IdentificacionAjuste
    % Modelos no lineales en MATLAB para contrastar la friccion con los datos de Simulink.

    methods (Static)
        function T = narx(d, res)
            % NARX de dos retardos con base impar para distinguir la direccion del giro.
            y = d.y(d.ajuste);
            u = d.u(d.ajuste);
            Y = y(2:end-1);
            X = [Y diff(y(1:end-1)) u(2:end-1) u(1:end-2) tanh(Y)];
            inicio = [X\diff(y(2:end)); 1];
            % Los limites preservan amortiguamiento y una transicion de signo positiva.
            minimo = [-0.2; -0.6; 0; -2; -0.3; 0.05];
            maximo = [-1e-4; 0.6; 2; 2; 0; 3];
            simular = @(p) IdentificacionAjuste.recursion(p,u,y(1));
            opciones = optimoptions('lsqnonlin','Display','off','MaxIterations',30);
            p = lsqnonlin(@(p) simular(p)-y, max(min(inicio,maximo),minimo), minimo,maximo,opciones);
            yhat = IdentificacionAjuste.recursion(p,d.u,d.y(1));
            [ajuste,rmse,local] = Identificacion.puntuar(d,yhat);
            T = table(ajuste,rmse,local,p(1),p(2),p(3),p(4),p(5),p(6), ...
                'VariableNames',{'NRMSE_pct','RMSE_rad_s','RMSE_cero_rad_s','a','b','c','d','e','escala'});
            writetable(T,fullfile(res,'id_narx.csv'));
            disp(T);
        end

        function y = recursion(p,u,y0)
            % Realimenta solo las predicciones para no filtrar mediciones del tramo de prueba.
            y = zeros(size(u));
            y(1) = y0;
            diferencia = 0;
            previa = 0;
            for k = 1:numel(u)-1
                diferencia = p(1)*y(k) + p(2)*diferencia + p(3)*u(k) + p(4)*previa + p(5)*tanh(y(k)/p(6));
                y(k+1) = y(k) + diferencia;
                previa = u(k);
            end
        end

        function [T, V] = cajaGris(ensayos, res)
            % El ajuste conjunto distingue la pendiente en giro y el torque de Coulomb al invertir.
            p = Cubo.parametros();
            parametro = ["K_t"; "R"; "I_rueda"; "b_w"; "tau_c"];
            nominal = [p.K_t; p.R; p.I_rueda; p.b_w; p.tau_c];
            inicial = nominal.*[1.3; 0.7; 1.3; 0.7; 1.3];
            % El logaritmo evita escalas dispares y conserva positividad sin imponer el nominal.
            objetivo = @(z) IdentificacionAjuste.residuos(exp(z),ensayos,p);
            opciones = optimoptions('lsqnonlin','Display','off','MaxIterations',80, ...
                'FiniteDifferenceStepSize',1e-6,'FunctionTolerance',1e-6);
            [z,~,e,estado,~,~,J] = lsqnonlin(objetivo,log(inicial), ...
                log(inicial/4),log(inicial*4),opciones);
            estimado = exp(z);
            error_pct = 100*abs(estimado./nominal-1);
            % Covarianza por bloques para no suponer independencia entre muestras de 2 ms.
            desv = IdentificacionAjuste.desviacion(e,full(J));
            inferior = exp(z - 1.96*desv);
            superior = exp(z + 1.96*desv);
            T = table(parametro,nominal,inicial,estimado,error_pct,inferior,superior);
            writetable(T,fullfile(res,'id_parametros.csv'));
            disp(T);
            filas = cell(size(ensayos));
            for k = 1:numel(ensayos)
                d = ensayos{k};
                yhat = IdentificacionAjuste.motor(estimado,d.u,d.y(1),p);
                [ajuste,rmse,local] = Identificacion.puntuar(d,yhat);
                filas{k} = table(d.nombre,ajuste,rmse,local,estado,cond(full(J)), ...
                    'VariableNames',{'ensayo','NRMSE_pct','RMSE_rad_s','RMSE_cero_rad_s','estado','cond_J'});
            end
            V = vertcat(filas{:});
            writetable(V,fullfile(res,'id_gris.csv'));
            disp(V);
        end

        function e = residuos(parametros,ensayos,p)
            % Excluye el primer segundo para que la inicializacion no determine los parametros.
            bloques = cell(size(ensayos));
            for k = 1:numel(ensayos)
                d = ensayos{k};
                y = IdentificacionAjuste.motor(parametros,d.u(d.ajuste),d.y(1),p);
                primero = round(1/Cubo.TS)+1;
                bloques{k} = y(primero:end) - d.y(primero:numel(y));
            end
            e = vertcat(bloques{:});
        end

        function desv = desviacion(e,J)
            % Cada bloque de medio segundo abarca varias constantes de tiempo mecanicas.
            largo = round(0.5/Cubo.TS);
            suma = zeros(ceil(numel(e)/largo),size(J,2));
            for k = 1:size(suma,1)
                indices = (k-1)*largo+1:min(k*largo,numel(e));
                suma(k,:) = e(indices)'*J(indices,:);
            end
            influencia = suma/(J'*J);
            desv = sqrt(sum(influencia.^2,1))';
        end

        function y = motor(v,u,w,p)
            % El modelo gris fija inductancia y arrastre y estima el resto desde la velocidad.
            K = v(1); R = v(2); I = v(3); b = v(4); seca = v(5);
            subpasos = Cubo.SUBPASOS;
            h = Cubo.TS/subpasos;
            suave = Cubo.W_SUAVE;
            % Mapa RK4 de la parte lineal con entradas [voltaje; friccion no lineal].
            M = h*[-b/I K/I 0 -1/I; -K/p.L -R/p.L 1/p.L 0; zeros(2,4)];
            E = eye(4) + M + M^2/2 + M^3/6 + M^4/24;
            y = zeros(size(u));
            i = 0;
            for k = 1:numel(u)
                y(k) = w;
                for j = 1:subpasos
                    % Evalua el impulso de friccion en el punto medio del subpaso.
                    f = seca*tanh(w/suave) + p.c_d*w*abs(w);
                    medio = w + h/(2*I)*(K*i-b*w-f);
                    f = seca*tanh(medio/suave) + p.c_d*medio*abs(medio);
                    siguiente = E(1,1)*w + E(1,2)*i + E(1,3)*u(k) + E(1,4)*f;
                    i = E(2,1)*w + E(2,2)*i + E(2,3)*u(k) + E(2,4)*f;
                    w = siguiente;
                end
            end
        end
    end
end
