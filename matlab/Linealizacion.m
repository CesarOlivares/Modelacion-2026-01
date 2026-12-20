classdef Linealizacion
    % Contrasta la planta continua de Simulink con Euler-Lagrange en coordenadas fisicas.

    properties (Constant)
        RPM_ENSAYO = [0 100 500 1000 3000 6000]
        RPM_FINDOP = [0 3000]   % Pendiente maxima de Coulomb y giro lejos de la inversion.
        TOLERANCIA = 1e-6       % Umbral comun para matrices, polos y residuo del equilibrio.
    end

    methods (Static)
        function generar()
            % Los resultados de analisis se conservan separados de las figuras del informe.
            carpeta = Linealizacion.resultados();
            T = Linealizacion.familia();
            writetable(T, fullfile(carpeta, 'lin_equilibrios.csv'));
            Linealizacion.graficarPolos(T, carpeta);
            LinealizacionRango.generar(carpeta);
            % La sesion interactiva se conserva para repetir la comparacion en lote.
            captura = fullfile(carpeta,'lin_app.mat');
            if isfile(captura)
                datos = load(captura,'sys');
                Linealizacion.validarApp(datos.sys);
            end
        end

        function carpeta = resultados()
            % La ruta no depende del directorio desde el que se ejecuta MATLAB.
            carpeta = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'resultados');
            if ~isfolder(carpeta), mkdir(carpeta); end
        end

        function [x, u] = equilibrio(p, w)
            % Una rueda a velocidad constante solo necesita compensar las perdidas de giro.
            i = Cubo.friccion(w, p)/p.K_t;
            x = [0; 0; w; i];
            u = p.R*i + p.K_t*w;
        end

        function [A, B, pendiente] = jacobiano(p, w)
            % La derivada de w*abs(w) vale 2*abs(w) en ambos sentidos y cero en reposo.
            pendiente = p.tau_c/p.w_suave*(1 - tanh(w/p.w_suave)^2) + p.b_w + 2*p.c_d*abs(w);
            cubo = [p.M_grav 0 pendiente -p.K_t]/p.I_barra;
            rueda = [0 0 -pendiente p.K_t]/p.I_rueda - cubo;
            A = [0 1 0 0; cubo; rueda; 0 0 -p.K_t/p.L -p.R/p.L];
            B = [0; 0; 0; 1/p.L];
        end

        function mdl = modeloPlanta()
            % Aisla la planta real tras el puente para que findop no ajuste memorias del regulador.
            raiz = fileparts(fileparts(mfilename('fullpath')));
            origen = 'cubo';
            if ~bdIsLoaded(origen)
                load_system(fullfile(raiz, 'simulink', 'cubo.slx'));
                cerrar = onCleanup(@() close_system(origen, 0));
            end
            [~, nombre] = fileparts(tempname);
            mdl = matlab.lang.makeValidName(['planta_' nombre]);
            new_system(mdl);
            P = Cubo.paramSimulink(true, 1, zeros(4,1));
            ws = get_param(mdl, 'ModelWorkspace');
            assignin(ws, 'P', P);
            add_block([origen '/Planta'], [mdl '/Planta'], 'Position', [200 80 420 210]);
            add_block('simulink/Sources/In1', [mdl '/Voltaje'], 'Position', [50 105 80 125]);
            add_block('simulink/Sources/Constant', [mdl '/SinGolpe'], 'Value', '0', ...
                'Position', [50 165 80 195]);
            add_block('simulink/Sinks/Out1', [mdl '/Estado'], 'Position', [520 135 550 155]);
            add_line(mdl, 'Voltaje/1', 'Planta/1');
            add_line(mdl, 'SinGolpe/1', 'Planta/2');
            add_line(mdl, 'Planta/1', 'Estado/1');
            io = [linio([mdl '/Voltaje'],1,'input'); linio([mdl '/Planta'],1,'output')];
            setlinio(mdl, io);
        end

        function indice = indices(op)
            % Los estados de Simulink se ordenan por bloques y no por la notacion del cubo.
            nombres = string({op.States.Block});
            sufijos = ["/Int_th" "/Int_dth" "/Int_w" "/Int_i"];
            indice = zeros(1,4);
            for j = 1:4
                indice(j) = find(endsWith(nombres, sufijos(j)));
            end
        end

        function [op, errorOp] = punto(mdl, rpm, p)
            % Con findop se fija solo la velocidad. Se perturban i y u para verificar la convergencia.
            [x,u] = Linealizacion.equilibrio(p, rpm*Cubo.RPM);
            if ismember(rpm, Linealizacion.RPM_FINDOP)
                spec = operspec(mdl);
                idx = Linealizacion.indices(spec);
                spec.States(idx(3)).Known = true;
                spec.States(idx(3)).x = x(3);
                spec.States(idx(4)).x = x(4) + 0.001;
                spec.Inputs(1).u = u + 0.01;
                op = findop(mdl, spec, findopOptions('DisplayReport','off'));
            else
                op = operpoint(mdl);
                idx = Linealizacion.indices(op);
                for j = 1:4
                    op.States(idx(j)).x = x(j);
                end
                op.Inputs(1).u = u;
            end
            idx = Linealizacion.indices(op);
            xop = [op.States(idx).x]';
            errorOp = norm([xop-x; op.Inputs(1).u-u], inf);
        end

        function errores = comparar(sys, A, B)
            % La salida x = C*z permite comparar matrices sin depender del orden interno de z.
            As = sys.C*sys.A/sys.C;
            Bs = sys.C*sys.B;
            errores = [max(abs(As-A),[],'all'), max(abs(Bs-B)), ...
                max(abs(sort(eig(As)) - sort(eig(A))))];
        end

        function T = familia()
            % Compara seis equilibrios con el mismo diagrama y cierra la copia aunque falle una prueba.
            mdl = Linealizacion.modeloPlanta();
            cerrar = onCleanup(@() close_system(mdl,0));
            p = Cubo.parametros();
            filas = cell(numel(Linealizacion.RPM_ENSAYO),1);
            for k = 1:numel(filas)
                rpm = Linealizacion.RPM_ENSAYO(k);
                [x,u] = Linealizacion.equilibrio(p, rpm*Cubo.RPM);
                [A,B,b] = Linealizacion.jacobiano(p,x(3));
                [op,errOp] = Linealizacion.punto(mdl,rpm,p);
                sys = linearize(mdl, getlinio(mdl), op);
                err = Linealizacion.comparar(sys,A,B);
                residuo = norm(Cubo.derivadas(x,u,p),inf);
                polos = sort(eig(A),'ComparisonMethod','real')';
                filas{k} = [rpm, x(4), u, b, b/p.b_w, polos, residuo, ...
                    ismember(rpm, Linealizacion.RPM_FINDOP), errOp, err];
            end
            T = array2table(vertcat(filas{:}), 'VariableNames', ...
                {'rpm','i_A','u_V','pendiente_Nms_rad','razon_viscosa','p1','p2','p3','p4', ...
                'residuo','findop','error_op','error_A','error_B','error_polos'});
            % Se exige el mismo umbral para el residuo fisico y la equivalencia entre entornos.
            errores = T{:,{'residuo','error_op','error_A','error_B','error_polos'}};
            if any(~isfinite(errores) | errores >= Linealizacion.TOLERANCIA,'all')
                error('Cubo:Linealizacion','El equilibrio o el Jacobiano no concuerdan con Simulink.');
            end
        end

        function T = compararApp(sys)
            % Archiva solo el modelo que el usuario exporto de Model Linearizer y que paso el contraste.
            T = Linealizacion.validarApp(sys);
            save(fullfile(Linealizacion.resultados(),'lin_app.mat'),'sys');
        end

        function T = validarApp(sys)
            % Contrasta la exportacion de la app en el origen contra dos calculos independientes.
            if ~isa(sys,'ss') || ~isequal(size(sys),[4 1]) || size(sys.A,1) ~= 4 || ...
                    rank(sys.C) ~= 4 || sys.Ts ~= 0 || any(sys.D,'all')
                error('Cubo:App','Exporta la planta continua con entrada u y salida de cuatro estados.');
            end
            [A,B] = Linealizacion.jacobiano(Cubo.parametros(),0);
            mdl = Linealizacion.modeloPlanta();
            cerrar = onCleanup(@() close_system(mdl,0));
            ref = linearize(mdl,getlinio(mdl));
            err = [Linealizacion.comparar(sys,A,B);
                   Linealizacion.comparar(ref,A,B);
                   Linealizacion.comparar(sys,ref.C*ref.A/ref.C,ref.C*ref.B)];
            if any(~isfinite(err) | err >= Linealizacion.TOLERANCIA,'all')
                error('Cubo:App','Revisa el punto de operacion y la seleccion de entradas y salidas.');
            end
            T = array2table(err,'VariableNames',{'error_A','error_B','error_polos'});
            T.comparacion = ["app_analitico"; "linearize_analitico"; "app_linearize"];
            writetable(T,fullfile(Linealizacion.resultados(),'lin_app.csv'));
        end

        function graficarPolos(T,carpeta)
            % Paneles separados evitan que el polo electrico oculte el modo inestable del cubo.
            f = figure('Visible','off','Position',[0 0 980 620]);
            cerrar = onCleanup(@() close(f));
            theme(f,'light');
            tiledlayout(2,2);
            polos = T{:,{'p4','p3','p2','p1'}};
            nombres = ["Polo inestable","Polo estable más lento","Modo de la rueda","Modo eléctrico"];
            for k = 1:4
                nexttile;
                plot(T.rpm,polos(:,k),'-o','LineWidth',1.5);
                xlabel('Velocidad de equilibrio [rpm]');
                ylabel('Parte real [1/s]');
                title(nombres(k));
                grid on
            end
            exportgraphics(f,fullfile(carpeta,'lin_polos.png'),'Resolution',170);
        end
    end
end
