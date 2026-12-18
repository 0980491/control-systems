clear; clc; close all;

m  = 30.6;   g  = 9.81;    b  = 0.50;
R  = 10.0;    L0 = 0.200;   L1 = 0.0010;
C  = 0.50;

z0 = 0.050;
i0 = sqrt(m*g*z0^2/C);
V0 = R*i0;
L_eq = L0 + L1/z0;

fprintf('\n Punto de operación\n');
fprintf('  z0 = %.4f m  |  i0 = %.4f A  |  V0 = %.4f V  |  L_eq = %.4f H\n', ...
    z0, i0, V0, L_eq);

%% Linealisar
a21 =  2*C*i0^2/(m*z0^3);
a22 = -b/m;
a23 =  2*C*i0/(m*z0^2);
a31 =  (L1/z0^2)*(V0 - R*i0)/L_eq^2;
a33 = -R/L_eq;
b3  =  1/L_eq;

A  = [0 1 0; a21 a22 a23; a31 0 a33];
B  = [0; 0; b3];
Bd = [0; 1/m; 0];
Cm = [1 0 0];

G  = tf(ss(A, B,  Cm, 0));
Gd = tf(ss(A, Bd, Cm, 0));

fprintf('\n G(s) = Z(s)/V(s)');  G   %#ok<NOPTS>
fprintf('\n Gd(s) = Z(s)/F_pert(s)'); 
%%
polos = eig(A);
fprintf('\n Polos lazo abierto\n'); disp(polos);

%%
%Kp  = 30;        Ki = 20;       Kd = 10;
%tau = 0.005;
%Imax = 0.1;
%Vmin = 0;  Vmax = 24;

%s = tf('s');
%S_s  = feedback(1, C_tf*G);   
%C_tf = Kp + Ki/s + (Kd*s)/(tau*s + 1);
%fprintf('\n=== Controlador C(s) ===\n'); C_tf  %#ok<NOPTS>

%T_cl = feedback(C_tf*G, 1);        
%T_d  = Gd * S_s;                  

%fprintf('\n=== T(s) lazo cerrado (ref -> z) ===\n');
%fprintf('\n=== T_d(s) lazo cerrado (F_pert -> z) ===\n');
%polos_cl = pole(T_cl);
%fprintf('\nPolos lazo cerrado:\n'); disp(polos_cl);

Kp  = 30;   Ki = 20;   Kd = 10;
tau = 0.005;
Imax = 0.1;
Vmin = 0;   Vmax = 24;

s = tf('s');
C_tf = Kp + Ki/s + (Kd*s)/(tau*s + 1);
fprintf('\n Controlador C(s) \n'); C_tf  %#ok<NOPTS>

T_cl = feedback(C_tf*G, 1);
S_s  = feedback(1, C_tf*G);
T_d  = Gd * S_s;

fprintf('\n T(s) lazo cerrado (ref -> z) \n'); T_cl %#ok<NOPTS>
fprintf('\n T_d(s) lazo cerrado (F_pert -> z) \n'); T_d %#ok<NOPTS>

fprintf('\nPolos lazo cerrado:\n'); disp(pole(T_cl));

%% Escalon

%z_ref1 = z0*ones(N,1);
%z_ref1(t >= t_step) = 0.052;             
%x0_1 = [z0; 0; i0];                       

Tsim = 20;  dt = 1e-4;
t = (0:dt:Tsim).';  N = numel(t);


z_ref1 = z0*ones(N,1);
x0_1   = [0.045; 0; i0];        

[z1, v1, i1, V1] = simular_maglev(t, z_ref1, x0_1, ...
    m,g,b,R,L0,L1,C, z0,V0, Kp,Ki,Kd,tau,Imax,Vmin,Vmax, zeros(N,1));

info = stepinfo(z1*1000, t, 50, 'RiseTimeLimits',[0.1 0.9]);

fprintf('\n Prueba 1 \n');
fprintf('  Tiempo de subida (10-90%%): %.4f s\n', info.RiseTime);
fprintf('  Tiempo de asentamiento (2%%): %.4f s\n', info.SettlingTime);
fprintf('  Overshoot: %.2f %%\n', info.Overshoot);
%%fprintf('  Undershoot: %.2f %%\n', info.Undershoot);
fprintf('  Valor final: %.4f mm\n', z1(end)*1000);

%% Escalon variable
z_ref2 = z0*ones(N,1);
z_ref2(t >= 3  & t < 8 ) = 0.052;
z_ref2(t >= 8  & t < 13) = 0.048;
z_ref2(t >= 13        ) = 0.050;
x0_2 = [z0; 0; i0];
[z2, v2, i2, V2] = simular_maglev(t, z_ref2, x0_2, ...
    m,g,b,R,L0,L1,C, z0,V0, Kp,Ki,Kd,tau,Imax,Vmin,Vmax, zeros(N,1));

%% Perturbaciones

amp50  = 3;  
amp100 = 1.5; 

pert = zeros(N,1);
mask = (t >= 2) & (t <= 18);
pert(mask) = amp50*sin(2*pi*50*t(mask)) + amp100*sin(2*pi*100*t(mask));

x0_3 = [z0; 0; i0];
[z3, v3, i3, V3] = simular_maglev(t, z0*ones(N,1), x0_3, ...
    m,g,b,R,L0,L1,C, z0,V0, Kp,Ki,Kd,tau,Imax,Vmin,Vmax, pert);

err3 = (z0 - z3)*1e6;  

z_ol_eq = zeros(size(t));
w_p = 2*pi*[50 100];
A_p = [amp50 amp100];
for kk = 1:numel(w_p)
    H = squeeze(freqresp(Gd, w_p(kk)));
    z_ol_eq = z_ol_eq + A_p(kk)*abs(H)*sin(w_p(kk)*t + angle(H));
end
z_ol_eq(~mask) = 0;
z_ol_eq_um = z_ol_eq*1e6;

fprintf('\n Perturbaciones \n');
fprintf('  Amplitud pert. (fuerza):[%.2f N @ 50Hz, %.2f N @ 100Hz]\n', amp50, amp100);
fprintf('  Desplazamiento equivalente OL:%.3f um (pico)\n', max(abs(z_ol_eq_um)));
fprintf('  Error lazo cerrado (transitorio):%.3f um (pico)\n', max(abs(err3)));
fprintf('  Error lazo cerrado (estacionario):%.3f um (pico, t>5s)\n', ...
    max(abs(err3(t>5 & t<15))));

%% 
freqs_exp = [5 10 20 30 50 80 100 150 200 300];
amp_F = 0.30;                                      
amp_err = zeros(size(freqs_exp));

fprintf('\n=== Barrido de frecuencias ===\n');
for k = 1:numel(freqs_exp)
    f  = freqs_exp(k);
    Tb = 2;
    tb = (0:dt:Tb).';
    pb = amp_F*sin(2*pi*f*tb);
    [zb, ~, ~, ~] = simular_maglev(tb, z0*ones(size(tb)), [z0;0;i0], ...
        m,g,b,R,L0,L1,C, z0,V0, Kp,Ki,Kd,tau,Imax,Vmin,Vmax, pb);
    ssm = tb >= 1;
    amp_err(k) = (max(zb(ssm)) - min(zb(ssm)))/2;
    fprintf('  f = %3d Hz -> amp_error = %.4f um\n', f, amp_err(k)*1e6);
end

w_th = logspace(0, 3.3, 300);
mag_Td = squeeze(bode(T_d, w_th));
mag_Gd = squeeze(bode(Gd,  w_th));
f_th   = w_th/(2*pi);

%% 
[y_lin, ~] = lsim(T_cl, (z_ref1 - z0), t);   % respuesta en desviaciones
z_lin_mm   = (y_lin + 0.045) * 1000;          % CI 45 mm + convertir a mm

%% GRÁFICOS - EXPERIMENTOS PRINCIPALES --------------------------------
figure('Name','Exp 1 - Escalón real','Position',[80 80 900 420]);
plot(t, z_ref1*1000, 'r--','LineWidth',1.2); hold on;
plot(t, z1*1000, 'b', 'LineWidth',1.5);
plot(t, z_lin_mm, 'k:', 'LineWidth',1.2);
grid on; xlim([0 5]);
xlabel('Tiempo [s]'); ylabel('Posición z(t) [mm]');
title('Experimento 1: Escalón real de 45 \rightarrow 50 mm');
legend('Referencia','No lineal (lazo cerrado)','Lineal T(s)','Location','best');

figure('Name','Exp 2 - Seguimiento','Position',[60 60 900 420]);
plot(t, z_ref2*1000,'r--','LineWidth',1.3); hold on;
plot(t, z2*1000, 'b','LineWidth',1.5);
grid on; xlabel('Tiempo [s]'); ylabel('Posición [mm]');
title('Exp 2 - Seguimiento a referencia escalón variable');
legend('z_{ref}','z(t)');

figure('Name','Exp 3 - Error','Position',[60 60 900 420]);
plot(t, err3,'b','LineWidth',0.9);
grid on; xlim([2 2.5]);                 %  <-- ventana más amplia (500 ms)
xlabel('Tiempo [s]'); ylabel('Error [\mum]');
title('Exp 3 - Error bajo perturbación 50+100 Hz (ventana 500 ms)');

figure('Name','Diagrama de polos','Position',[60 60 700 500]);
pzmap(G); hold on; pzmap(T_cl);
legend('G(s) lazo abierto','T(s) lazo cerrado');
title('Polos lazo abierto vs lazo cerrado');

%% V(t) e i(t) POR EXPERIMENTO ----------------------------------------
figure('Name','Exp 1 - V e i','Position',[60 60 900 540]);
subplot(2,1,1);
plot(t, V1,'b','LineWidth',1.1); hold on;
yline(V0,'k--','V_0'); yline(Vmax,'r:','V_{max}'); yline(Vmin,'r:','V_{min}');
grid on; xlim([0 3]); ylabel('V(t) [V]');
title('Exp 1 - Voltaje aplicado');
subplot(2,1,2);
plot(t, i1,'b','LineWidth',1.1); hold on;
yline(i0,'k--','i_0'); yline(2.4,'r:','i_{max}');
grid on; xlim([0 3]); xlabel('Tiempo [s]'); ylabel('i(t) [A]');
title('Exp 1 - Corriente');

figure('Name','Exp 2 - V e i','Position',[60 60 900 540]);
subplot(2,1,1);
plot(t, V2,'b','LineWidth',1.1); hold on;
yline(V0,'k--','V_0'); yline(Vmax,'r:','V_{max}');
grid on; ylabel('V(t) [V]');
title('Exp 2 - Voltaje aplicado');
subplot(2,1,2);
plot(t, i2,'b','LineWidth',1.1); hold on;
yline(i0,'k--','i_0'); yline(2.4,'r:','i_{max}');
grid on; xlabel('Tiempo [s]'); ylabel('i(t) [A]');
title('Exp 2 - Corriente');

figure('Name','Exp 3 - V e i','Position',[60 60 900 540]);
subplot(2,1,1);
plot(t, V3,'b','LineWidth',0.9); hold on;
yline(V0,'k--','V_0');
grid on; xlim([5 5.2]); ylabel('V(t) [V]');
title('Exp 3 - Voltaje (zoom 200 ms, perturbación activa)');
subplot(2,1,2);
plot(t, i3,'b','LineWidth',0.9); hold on;
yline(i0,'k--','i_0');
grid on; xlim([5 5.2]); xlabel('Tiempo [s]'); ylabel('i(t) [A]');
title('Exp 3 - Corriente (zoom 200 ms)');

%% RECHAZO DE PERTURBACIONES: dos paneles complementarios -----
idx_pert_plot = find(t >= 5 & t <= 5.5);
ds_pert = 10;
idx_pert_ds   = idx_pert_plot(1:ds_pert:end);

figure('Name','Exp 3 - Rechazo de Perturbaciones','Position',[60 60 1200 460]);
% --- Panel derecho: fuerza entrada [N] (eje izq) vs error CL [µm] (eje der) ---
plot(t(idx_pert_ds), pert(idx_pert_ds), 'g-', 'LineWidth', 2.5);
ylabel('Fuerza de perturbación [N]');
yyaxis right
plot(t(idx_pert_ds), err3(idx_pert_ds), 'b-', 'LineWidth', 1.5);
ylabel('Error de posición [\mum]');
xlabel('Tiempo [s]');
grid on;
legend('Fuerza pert. [N]','Error CL [\mum]','Location','best','FontSize',9);

sgtitle('Exp 3 – Rechazo de Perturbaciones (ventana 5–5.5 s)', ...
    'FontSize', 12, 'FontWeight', 'bold');

%% ATENUACIÓN vs FRECUENCIA -------------------------------------------
figure('Name','Atenuación vs frecuencia','Position',[60 60 900 520]);
semilogx(f_th, 20*log10(mag_Gd),'k--','LineWidth',1.2); hold on;
semilogx(f_th, 20*log10(mag_Td),'b-','LineWidth',1.6);
semilogx(freqs_exp, 20*log10(amp_err/amp_F),'ro','MarkerSize',8,'LineWidth',1.4);
xline(50,  'm:','50 Hz','LabelVerticalAlignment','bottom');
xline(100, 'm:','100 Hz','LabelVerticalAlignment','bottom');
grid on;
xlabel('Frecuencia [Hz]');
ylabel('|Z/F_{pert}|  [dB ref 1 m/N]');
title('Atenuación de perturbaciones senoidales - teórica vs experimental');
legend('|G_d(j\omega)| lazo abierto', ...
       '|T_d(j\omega)| lazo cerrado', ...
       'Experimental (barrido)', ...
       'Location','best');

atten_dB = 20*log10(mag_Gd./mag_Td);
figure('Name','Atenuación (mejora)','Position',[60 60 900 420]);
semilogx(f_th, atten_dB,'b','LineWidth',1.6); hold on;
xline(50,'m:','50 Hz');  xline(100,'m:','100 Hz');
grid on;
xlabel('Frecuencia [Hz]');
ylabel('Atenuación introducida por el control [dB]');
title('Mejora del lazo cerrado sobre el lazo abierto');

%% RESUMEN -------------------------------------------------------------
fprintf('\n=== Resumen ===\n');
fprintf('  Overshoot (Exp 1):          %.2f %%\n', info.Overshoot);
fprintf('  Tiempo de subida:           %.4f s\n', info.RiseTime);
fprintf('  Tiempo asentamiento (2%%):  %.4f s\n', info.SettlingTime);

[~,i50]  = min(abs(f_th-50));
[~,i100] = min(abs(f_th-100));
fprintf('  Atenuación a 50 Hz:  %.1f dB\n', atten_dB(i50));
fprintf('  Atenuación a 100 Hz: %.1f dB\n', atten_dB(i100));
fprintf('\nFIN.\n');


%%
function [z_out, v_out, i_out, V_out] = simular_maglev(t, z_ref, x0, ...
    m,g,b,R,L0,L1,C, z0,V0, Kp,Ki,Kd,tau,Imax,Vmin,Vmax, pert) %#ok<INUSD>

    N  = numel(t);  dt = t(2)-t(1);
    x  = zeros(3,N);  x(:,1) = x0;
    V_out = zeros(N,1);  V_out(1) = V0;

    I_int    = 0;
    df_state = 0;
    e_prev   = z_ref(1) - x(1,1);

    for k = 1:N-1
        e = z_ref(k) - x(1,k);

        I_int = I_int + e*dt;
        I_int = max(min(I_int, Imax), -Imax);

        de = (e - e_prev)/dt;
        df_state = df_state + (Kd*de - df_state)*dt/tau;
        e_prev = e;

        u_pid = Kp*e + Ki*I_int + df_state;
        V_cmd = max(min(V0 + u_pid, Vmax), Vmin);
        V_out(k+1) = V_cmd;

        f = @(xx) dinamica(xx, V_cmd, pert(k), m,g,b,R,L0,L1,C);
        k1 = f(x(:,k));
        k2 = f(x(:,k) + 0.5*dt*k1);
        k3 = f(x(:,k) + 0.5*dt*k2);
        k4 = f(x(:,k) +     dt*k3);
        x(:,k+1) = x(:,k) + dt*(k1 + 2*k2 + 2*k3 + k4)/6;
    end

    z_out = x(1,:).';
    v_out = x(2,:).';
    i_out = x(3,:).';
end

function dx = dinamica(x, V, F_pert, m,g,b,R,L0,L1,C)
    z  = max(x(1), 1e-6);
    zd = x(2);
    i  = x(3);
    L  = L0 + L1/z;
    F_mag = C*i^2/z^2;
    dx    = zeros(3,1);
    dx(1) = zd;
    dx(2) = (F_mag - m*g - b*zd + F_pert)/m;
    dx(3) = (V - R*i)/L;
end