classdef LinealizacionRango
    % Contrasta la primera variacion digital en reposo con las trayectorias no lineales del A2.

    properties (Constant)
        HORIZONTE_S = 0.5    % Cubre la recuperacion nominal y evita extrapolar mucho tras la caida.
        UMBRAL_PCT = 10      % Criterio de error relativo del ensayo de linealizacion.
    end

    methods (Static)
        function generar(carpeta)
            % Conserva los cuatro barridos y explicita si algun caso nunca supera el umbral.
            T = LinealizacionRango.barrido();
            writetable(T, fullfile(carpeta,'lin_rango.csv'));
            LinealizacionRango.graficar(T,carpeta);
        end

        function T = barrido()
            % Los dos lazos comparten el mismo Jacobiano y el mismo muestreo con ZOH.
            p = Cubo.parametros();
            [A,B] = Linealizacion.jacobiano(p,0);
            [Ad,Bd] = Cubo.discretizar(A,B,Cubo.TS);
            pid = Cubo.pidPolos(Cubo.parametros(false));
            nulo = struct('tipo','lqr','K',zeros(1,4));
            % La ley local incluye la integral candidata de la muestra actual.
            [~,F] = Diseno.retorno(Ad,Bd,pid);
            casos = {nulo, Ad, 'abierto'; pid, F, 'PID'};
            bloques = cell(2,2);
            for j = 1:2
                for limitado = [false true]
                    planta = p;
                    if ~limitado, planta.I_max_A = Inf; end
                    bloque = LinealizacionRango.ensayos(planta,casos{j,1},casos{j,2});
                    bloque.lazo = repmat(string(casos{j,3}),height(bloque),1);
                    bloque.limite_corriente = repmat(limitado,height(bloque),1);
                    bloques{j,1+limitado} = bloque;
                end
            end
            T = vertcat(bloques{:});
        end

        function T = ensayos(p,c,F)
            % La respuesta lineal escala con el angulo inicial, basta una trayectoria unitaria.
            n = round(LinealizacionRango.HORIZONTE_S/Cubo.TS)+1;
            unidad = zeros(n,1);
            z = eye(size(F,1),1);
            for k = 1:n
                unidad(k) = z(1);
                z = F*z;
            end
            datos = zeros(30,4);
            for grados = 1:30
                x0 = [grados*Cubo.DEG; 0; 0; 0];
                ensayo = Cubo.escenario(x0,LinealizacionRango.HORIZONTE_S);
                [t,X] = Cubo.simular(p,c,ensayo);
                [rms,rel,fin] = LinealizacionRango.errorAngular(t,X(:,1),unidad*x0(1));
                datos(grados,:) = [grados rms/Cubo.DEG rel fin];
            end
            T = array2table(datos,'VariableNames',{'theta0_deg','rms_deg','relativo_pct','fin_s'});
            T.supera_umbral = T.relativo_pct > LinealizacionRango.UMBRAL_PCT;
        end

        function [rms,rel,fin] = errorAngular(t,nl,li)
            % La primera muestra de apoyo cierra el registro valido del modelo sobre la arista.
            ultimo = find(abs(nl)>=Cubo.ANGULO_CAIDA,1);
            if isempty(ultimo), ultimo = numel(t); end
            idx = 1:ultimo;
            rms = sqrt(mean((li(idx)-nl(idx)).^2));
            rel = 100*rms/sqrt(mean(nl(idx).^2));
            fin = t(ultimo);
        end

        function graficar(T,carpeta)
            % Los estilos permiten distinguir casos incluso si las dos curvas coinciden.
            f = figure('Visible','off','Position',[0 0 1000 420]);
            cerrar = onCleanup(@() close(f));
            theme(f,'light');
            tiledlayout(1,2);
            lazos = ["abierto" "PID"];
            titulos = ["Lazo abierto" "Lazo cerrado con PID"];
            estilo = {'-','o--'};
            for j = 1:2
                nexttile;
                hold on
                casos = T(T.lazo == lazos(j),:);
                for limite = [false true]
                    filas = casos(casos.limite_corriente == limite,:);
                    plot(filas.theta0_deg,filas.relativo_pct,estilo{limite+1},'LineWidth',1.4,...
                        'MarkerIndices',1:3:height(filas));
                end
                % El error con PID abarca mas de dos ordenes de magnitud respecto al umbral.
                if j == 1
                    ylim([0 12])
                else
                    set(gca,'YScale','log')
                    ylim([7 1800])
                end
                etiqueta = sprintf('Umbral del %g %%',LinealizacionRango.UMBRAL_PCT);
                yline(LinealizacionRango.UMBRAL_PCT,':',etiqueta,'LabelHorizontalAlignment','left');
                grid on
                xlabel('Inclinación inicial [°]');
                ylabel('Error RMS relativo [%]');
                title(titulos(j))
                legend('Sin límite de corriente','Con ESCON','Location','west')
            end
            exportgraphics(f,fullfile(carpeta,'lin_rango.png'),'Resolution',170);
        end
    end
end
