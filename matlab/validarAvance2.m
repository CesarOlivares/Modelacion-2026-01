function resultado = validarAvance2()
% Repite casos representativos del protocolo integrado en MATLAB y Simulink.
raiz = fileparts(fileparts(mfilename('fullpath')));
res = fullfile(raiz,'resultados','avance2');
entrada = fullfile(res,'validacion_entrada');
casos = readtable(fullfile(entrada,'casos.csv'),'TextType','string');
python = readtable(fullfile(entrada,'python.csv'),'TextType','string');
mdl = CuboSimulink.construirSimulink(fullfile(raiz,'simulink','cubo.slx'));
cierre = onCleanup(@() close_system(mdl,0)); %#ok<NASGU>
% El modelo multipulso es generado para esta prueba y se guarda fuera de Git.
mdlLargo = CuboSimulink.construirSimulink(fullfile(entrada,'cubli_golpes.slx'),25);
cierreLargo = onCleanup(@() close_system(mdlLargo,0)); %#ok<NASGU>
salida = fullfile(res,'validacion.csv');
filas = cell(2*height(casos), 12);
controlNombres = ["PID","LQR","PID-rueda","LQI"];
for k = 1:height(casos)
    cs = casos(k,:);
    nombre = cs.caso;
    x0 = [cs.theta0_rad;0;0;0];
    P = Cubo.paramSimulink(logical(cs.completo),cs.controlador,x0, ...
        sesgo=cs.sesgo_rad, delta_cm=cs.delta_m, ...
        tau_patada=Cubo.TORQUE_GOLPE_NM*(cs.n_golpes>0));
    P.I_max_A = cs.i_max_A;
    inicio = P.t_patada + (0:cs.n_golpes-1)*P.periodo_golpe;
    % La tolerancia asigna al mismo lado de la discontinuidad los extremos coincidentes.
    toleranciaPulso = 1e-12 * (cs.n_golpes>1);
    torque = @(t) P.tau_patada*any(t+toleranciaPulso>=inicio & t+toleranciaPulso<inicio+P.dur_patada);
    r = python(python.caso==nombre,:);
    ref = r{:,{'theta','theta_dot','w','i'}};
    eventoPy = evento(r.t_s,ref,cs.duracion_s);
    op = Cubo.escenario(x0,cs.duracion_s,tau_d=torque,sesgo=cs.sesgo_rad);
    controladores = {Cubo.pidPolos(Cubo.parametros(false)),struct('tipo','lqr','K',P.K), ...
                     Cubo.pidRueda(Cubo.parametros(false)),struct('tipo','lqi','K',P.K_lqi)};
    [tM, XM, UM] = Cubo.simular(P,controladores{cs.controlador},op);
    registros = cell(2,3);
    registros(1,:) = {tM,XM,UM};
    modeloSim = mdl;
    if cs.n_golpes>1, modeloSim=mdlLargo; end
    in = Simulink.SimulationInput(modeloSim).setVariable('P',P);
    in = in.setModelParameter('StopTime',num2str(cs.duracion_s));
    out = sim(in);
    registros(2,:) = {(0:size(out.x_sim,1)-1)'*P.Ts,out.x_sim,out.u_sim};
    for j = 1:2
        fuentes = ["MATLAB","Simulink"];
        t = registros{j,1}; X = registros{j,2}; U = registros{j,3};
        eventoOtro = evento(t,X,cs.duracion_s);
        intervalo = min([cs.duracion_s,t(end),eventoPy,eventoOtro],[],'omitnan');
        n = min(numel(t),find(r.t_s<=intervalo+1e-9,1,'last'));
        if n<2 || any(abs(r.t_s(1:n)-t(1:n))>1e-10) || any(~isfinite([X(:);U(:)]))
            error('Cubli:Validacion','Malla o estados incorrectos para %s en %s.',nombre,fuentes(j));
        end
        e = max(abs(X(1:n,:)-ref(1:n,:)),[],1);
        e = [e(1:2)/Cubo.DEG e(3)/Cubo.RPM e(4)];
        eu = max(abs(U(1:n-1)-r.u(1:n-1)));
        % Tolerancias por canal, por debajo de las escalas interpretadas en el informe.
        modeloOK = all(e <= [1e-3, 1e-2, 0.5, 0.02]) && eu<=0.03;
        eventoOK = (isnan(eventoPy) && isnan(eventoOtro)) || abs(eventoPy-eventoOtro)<=P.Ts+1e-12;
        filas(2*(k-1)+j,:) = {nombre,controlNombres(cs.controlador),fuentes(j),t(n),...
                             e(1),e(2),e(3),e(4),eu,eventoPy,eventoOtro,modeloOK && eventoOK};
    end
    fprintf('%s: contraste completo\n',nombre);
end
resultado = cell2table(filas,'VariableNames',{'caso','controlador','fuente','hasta_s',...
    'error_theta_deg','error_giro_deg_s','error_w_rpm','error_i_A','error_u_V',...
    'caida_python_s','caida_plataforma_s','aprobado'});
writetable(resultado,salida);
% Exporta el diagrama canónico del mismo modelo que se reproduce.
figuras = fullfile(res,'figuras');
if ~isfolder(figuras), mkdir(figuras); end
print(['-s' mdl],'-dpng','-r200',fullfile(figuras,'simulink.png'));
disp(resultado(:,{'caso','fuente','error_theta_deg','error_w_rpm','aprobado'}));
assert(all(resultado.aprobado),'Hay verificaciones fuera de tolerancia. Consulte validacion.csv.');
end

function ts = evento(t,X,duracion)
% El contacto puede cortar Simulink justo antes de su próxima muestra.
k = find(abs(X(:,1))>=Cubo.ANGULO_CAIDA,1);
ts = NaN;
if ~isempty(k)
    ts = t(k);
elseif t(end) < duracion-Cubo.TS/2
    ts = t(end);
end
end
