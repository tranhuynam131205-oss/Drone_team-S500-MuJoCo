%% ve_chuong4.m
% Vẽ Hình 4.2 - 4.8 từ log MuJoCo
clear; clc; close all;

%% ===== 1. Đọc log =====
logFile = "../flight_log.csv";
if ~isfile(logFile) || dir(logFile).bytes < 100
    logFile = "../flight_log_backup.csv";
end

opts = {'Delimiter',';','CommentStyle','#','VariableNamingRule','preserve'};
D = readtable(logFile, opts{:});
if ~isnumeric(D.t) || all(isnan(D.t))          % thử lại nếu dấu thập phân là dấu phẩy
    D = readtable(logFile, opts{:}, 'DecimalSeparator', ',');
end
for k = 1:width(D)                              % cột nào còn là chữ thì ép về số
    if ~isnumeric(D.(k))
        D.(k) = str2double(strrep(string(D.(k)), ',', '.'));
    end
end

D.t = D.t - D.t(1);                             % dời t về 0 (log bắt đầu ở 54.28 s)

fprintf('File: %s | %d dòng | t = %.2f .. %.2f s\n', ...
    logFile, height(D), min(D.t), max(D.t));

t   = D.t;
xd  = D.xd;  yd  = D.yd;  zd  = D.zd;
x   = D.x;   y   = D.y;   z   = D.z;
vx  = D.vx;  vy  = D.vy;  vz  = D.vz;

roll  = D.roll;  pitch = D.pitch;  yaw = D.yaw;
Ttot  = D.T;
F1 = D.F1; F2 = D.F2; F3 = D.F3; F4 = D.F4;

roll_cmd   = D.roll_cmd;
pitch_cmd  = D.pitch_cmd;
roll_true  = D.roll_true;
pitch_true = D.pitch_true;
yaw_true   = D.yaw_true;

%% ===== 2. Cấu hình =====
outDir = ".";   % hình xuất ngay trong thư mục figure/
if ~isfolder(outDir), mkdir(outDir); end

C = [0.1216 0.4667 0.7059;
     1.0000 0.4980 0.0549;
     0.1725 0.6275 0.1725;
     0.8392 0.1529 0.1569;
     0.5804 0.4039 0.7412;
     0.5490 0.3373 0.2941];

set(groot, 'defaultAxesFontName', 'Times New Roman');
set(groot, 'defaultTextFontName', 'Times New Roman');
set(groot, 'defaultAxesColor', 'w');
set(groot, 'defaultAxesXColor', 'k');
set(groot, 'defaultAxesYColor', 'k');
set(groot, 'defaultAxesZColor', 'k');
set(groot, 'defaultTextColor', 'k');
set(groot, 'defaultAxesFontSize', 9);
set(groot, 'defaultTextFontSize', 9);
set(groot, 'defaultLineLineWidth', 0.8);
set(groot, 'defaultAxesGridAlpha', 0.25);
set(groot, 'defaultAxesTickDir', 'out');

%% ===== 3. Sai số =====
ex = xd - x;
ey = yd - y;
ez = zd - z;
e3 = sqrt(ex.^2 + ey.^2 + ez.^2);
w  = (t >= 12) & (t <= 33);

fprintf('RMSE 3D = %.1f mm\n', 1000*sqrt(mean(e3(w).^2)));
fprintf('e_max   = %.1f mm\n', 1000*max(e3(w)));
fprintf('RMSE x/y/z = %.1f / %.1f / %.1f mm\n', ...
    1000*sqrt(mean(ex(w).^2)), ...
    1000*sqrt(mean(ey(w).^2)), ...
    1000*sqrt(mean(ez(w).^2)));

%% ===== 4. Hình 4.2 =====
m1 = t <= 3.0;

fig = figure('Color','w','Units','inches','Position',[1 1 6.4 5.4]);
tiledlayout(3,1,'TileSpacing','compact','Padding','compact');

ax1 = nexttile;
plot(t(m1), roll(m1), '-', 'Color', C(1,:), 'LineWidth', 1.2); hold on;
plot(t(m1), roll_true(m1), '--', 'Color', C(2,:), 'LineWidth', 1.0);
grid on; box on;
ylabel('roll (độ)');
legend({'ước lượng','thực (qpos)'}, 'Location', 'northeast');
title('(a) Góc roll');
ylim(ax1, [-10 6]);   % NOISE: nới giới hạn cho dữ liệu có nhiễu

ax2 = nexttile;
plot(t(m1), pitch(m1), '-', 'Color', C(1,:), 'LineWidth', 1.2); hold on;
plot(t(m1), pitch_true(m1), '--', 'Color', C(2,:), 'LineWidth', 1.0);
grid on; box on;
ylabel('pitch (độ)');
legend({'ước lượng','thực (qpos)'}, 'Location', 'northeast');
title('(b) Góc pitch');
ylim(ax2, [-0.2 0.2]);   % NOISE: nới giới hạn cho dữ liệu có nhiễu

ax3 = nexttile;
plot(t(m1), abs(roll(m1)-roll_true(m1)), '-', 'Color', C(1,:), 'LineWidth', 1.2); hold on;
plot(t(m1), abs(pitch(m1)-pitch_true(m1)), '-', 'Color', C(2,:), 'LineWidth', 1.2);
grid on; box on;
ylabel('sai số (độ)');
xlabel('thời gian (s)');
legend({'|e_\phi|','|e_\theta|'}, 'Location', 'northeast');
title('(c) Sai số ước lượng');
ylim(ax3, [0 2]);   % NOISE: nới giới hạn cho dữ liệu có nhiễu

set(ax1, 'XTickLabel', []); set(ax2, 'XTickLabel', []);
linkaxes([ax1 ax2 ax3], 'x');
xlim(ax1, [0 3]);
save_fig(fig, fullfile(outDir, 'H4_2'));

%% ===== 5. Hình 4.3 =====
fig = figure('Color','w','Units','inches','Position',[1 1 6.4 4.6]);
tiledlayout(2,1,'TileSpacing','compact','Padding','compact');

ax1 = nexttile;
plot(t(m1), zd(m1), 'k--', 'LineWidth', 0.9); hold on;
plot(t(m1), z(m1), '-', 'Color', C(1,:), 'LineWidth', 1.4);
plot(t(m1), y(m1), '-', 'Color', C(2,:), 'LineWidth', 1.4);
grid on; box on;
ylabel('vị trí (m)');
legend({'đặt','z(t) độ cao','y(t) ngang'}, 'Location', 'southeast');
title('(a) Đáp ứng bước nhảy');

ax2 = nexttile;
plot(t(m1), x(m1)*1000, '-', 'Color', C(1,:), 'LineWidth', 1.4); hold on;
plot(t(m1), yaw(m1), '-', 'Color', C(2,:), 'LineWidth', 1.4);
grid on; box on;
ylabel('giá trị');
xlabel('thời gian (s)');
legend({'x(t) (mm)','\psi(t) (độ)'}, 'Location', 'northeast');
title('(b) Kênh x và góc hướng giữ quanh 0');
ylim(ax2, [-8 8]);   % NOISE: x(t) giao động ±6 mm

set(ax1, 'XTickLabel', []);
linkaxes([ax1 ax2], 'x');
xlim(ax1, [0 3]);
save_fig(fig, fullfile(outDir, 'H4_3'));

%% ===== 6. Hình 4.4 =====
m2 = t >= 3;

fig = figure('Color','w','Units','inches','Position',[1 1 7.2 3.4]);
tiledlayout(1,2,'TileSpacing','compact','Padding','compact');

ax1 = nexttile;
plot3(xd(m2), yd(m2), zd(m2), 'r--', 'LineWidth', 0.8); hold on;
plot3(x(m2), y(m2), z(m2), 'b-', 'LineWidth', 1.1);
grid on; box on; view(45, 30);
xlim([-1.1 1.1]); ylim([-1.1 1.1]); zlim([1 7]);
xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)');
title('(a) Quỹ đạo 3D');
legend({'đặt','thực'}, 'Location', 'northwest');
pbaspect(ax1, [1 1 0.75]);

ax2 = nexttile;
plot(xd(m2), yd(m2), 'r--', 'LineWidth', 0.8); hold on;
plot(x(m2), y(m2), 'b-', 'LineWidth', 0.9);
grid on; box on; axis equal;
xlim([-1.1 1.1]); ylim([-1.1 1.1]);
xlabel('x (m)'); ylabel('y (m)');
title('(b) Hình chiếu mặt phẳng ngang');
legend({'đặt','thực'}, 'Location', 'northeast');
save_fig(fig, fullfile(outDir, 'H4_4'));

%% ===== 7. Hình 4.5 =====
fig = figure('Color','w','Units','inches','Position',[1 1 6.6 5.0]);
tiledlayout(2,1,'TileSpacing','compact','Padding','compact');

ax1 = nexttile;
plot(t, xd, '--', 'Color', C(1,:), 'LineWidth', 0.7, 'HandleVisibility','off'); hold on;
plot(t, yd, '--', 'Color', C(2,:), 'LineWidth', 0.7, 'HandleVisibility','off');
plot(t, zd, '--', 'Color', C(3,:), 'LineWidth', 0.7, 'HandleVisibility','off');
hx = plot(t, x, '-', 'Color', C(4,:), 'LineWidth', 1.2);
hy = plot(t, y, '-', 'Color', C(5,:), 'LineWidth', 1.2);
hz = plot(t, z, '-', 'Color', C(6,:), 'LineWidth', 1.2);
grid on; box on;
ylabel('vị trí (m)');
legend([hx hy hz], {'x','y','z'}, 'Location', 'northwest', 'NumColumns', 3);
title('(a) Vị trí');

ax2 = nexttile;
hvx = plot(t, vx, '-', 'Color', C(1,:), 'LineWidth', 1.0); hold on;
hvy = plot(t, vy, '-', 'Color', C(2,:), 'LineWidth', 1.0);
hvz = plot(t, vz, '-', 'Color', C(3,:), 'LineWidth', 1.0);
grid on; box on;
ylabel('vận tốc (m/s)');
xlabel('thời gian (s)');
legend([hvx hvy hvz], {'v_x','v_y','v_z'}, 'Location', 'northwest', 'NumColumns', 3);
title('(b) Vận tốc');

set(ax1, 'XTickLabel', []);
linkaxes([ax1 ax2], 'x');
xlim(ax1, [0 40]);
save_fig(fig, fullfile(outDir, 'H4_5'));

%% ===== 8. Hình 4.6 =====
fig = figure('Color','w','Units','inches','Position',[1 1 6.6 4.8]);
tiledlayout(2,1,'TileSpacing','compact','Padding','compact');

ax1 = nexttile;
plot(t, ex*1000, '-', 'Color', C(1,:), 'LineWidth', 1.0); hold on;
plot(t, ey*1000, '-', 'Color', C(2,:), 'LineWidth', 1.0);
plot(t, ez*1000, '-', 'Color', C(3,:), 'LineWidth', 1.0);
grid on; box on;
ylabel('sai số (mm)');
legend({'e_x','e_y','e_z'}, 'Location', 'northeast', 'NumColumns', 3);
title('(a) Sai số từng trục');

ax2 = nexttile; hold on;
patch([3 12 12 3], [0 0 1300 1300], [1 0.65 0], ...
    'FaceAlpha', 0.12, 'EdgeColor', 'none', 'HandleVisibility', 'off');
patch([12 33 33 12], [0 0 1300 1300], [0 0.6 0], ...
    'FaceAlpha', 0.10, 'EdgeColor', 'none', 'HandleVisibility', 'off');
plot(t, e3*1000, 'k-', 'LineWidth', 1.2);
grid on; box on;
ylim([0 1300]);
ylabel('||e|| (mm)');
xlabel('thời gian (s)');
title('(b) Chuẩn sai số không gian');

set(ax1, 'XTickLabel', []);
linkaxes([ax1 ax2], 'x');
xlim(ax1, [0 40]);
save_fig(fig, fullfile(outDir, 'H4_6'));

%% ===== 9. Hình 4.7 =====
fig = figure('Color','w','Units','inches','Position',[1 1 6.6 4.8]);
tiledlayout(2,1,'TileSpacing','compact','Padding','compact');

ax1 = nexttile;
plot(t, roll_cmd, '--', 'Color', C(1,:), 'LineWidth', 0.9); hold on;
plot(t, roll, '-', 'Color', C(2,:), 'LineWidth', 1.1);
plot([0 40], [14.3 14.3], ':', 'Color', [0.5 0.5 0.5], ...
    'LineWidth', 0.8, 'HandleVisibility', 'off');
plot([0 40], [-14.3 -14.3], ':', 'Color', [0.5 0.5 0.5], ...
    'LineWidth', 0.8, 'HandleVisibility', 'off');
grid on; box on;
ylim([-15 15]); yticks(-15:5:15);
ylabel('roll (độ)');
legend({'lệnh','thực'}, 'Location', 'northwest', 'NumColumns', 2);
title('(a) Roll');

ax2 = nexttile;
plot(t, pitch_cmd, '--', 'Color', C(1,:), 'LineWidth', 0.9); hold on;
plot(t, pitch, '-', 'Color', C(2,:), 'LineWidth', 1.1);
plot([0 40], [14.3 14.3], ':', 'Color', [0.5 0.5 0.5], ...
    'LineWidth', 0.8, 'HandleVisibility', 'off');
plot([0 40], [-14.3 -14.3], ':', 'Color', [0.5 0.5 0.5], ...
    'LineWidth', 0.8, 'HandleVisibility', 'off');
grid on; box on;
ylim([-15 15]); yticks(-15:5:15);
ylabel('pitch (độ)');
xlabel('thời gian (s)');
legend({'lệnh','thực'}, 'Location', 'northwest', 'NumColumns', 2);
title('(b) Pitch (ngưỡng \pm14,3^\circ)');

set(ax1, 'XTickLabel', []);
linkaxes([ax1 ax2], 'x');
xlim(ax1, [0 40]);
save_fig(fig, fullfile(outDir, 'H4_7'));

%% ===== 10. Hình 4.8 =====
fig = figure('Color','w','Units','inches','Position',[1 1 6.6 4.8]);
tiledlayout(2,1,'TileSpacing','compact','Padding','compact');

mg = 1.46*9.81;

ax1 = nexttile;
plot(t, Ttot, '-', 'Color', 'm', 'LineWidth', 1.3); hold on;
plot([0 40], [mg mg], 'k--', 'LineWidth', 0.8, 'HandleVisibility', 'off');
grid on; box on;
ylim([12 22]);
ylabel('lực (N)');
legend({'T tổng'}, 'Location', 'northeast');
title('(a) Tổng lực đẩy');

ax2 = nexttile;
h1 = plot(t, F1, '-', 'Color', C(1,:), 'LineWidth', 1.0); hold on;
h2 = plot(t, F2, '-', 'Color', C(2,:), 'LineWidth', 1.0);
h3 = plot(t, F3, '-', 'Color', C(3,:), 'LineWidth', 1.0);
h4 = plot(t, F4, '-', 'Color', C(4,:), 'LineWidth', 1.0);
plot([0 40], [8 8], 'r:', 'LineWidth', 0.9, 'HandleVisibility', 'off');
grid on; box on;
ylim([0 8.5]);
ylabel('lực (N)');
xlabel('thời gian (s)');
legend([h1 h2 h3 h4], {'F_1','F_2','F_3','F_4'}, ...
    'Location', 'northeast', 'NumColumns', 4);
title('(b) Bốn cánh quạt (f_{max}=8 N)');

set(ax1, 'XTickLabel', []);
linkaxes([ax1 ax2], 'x');
xlim(ax1, [0 40]);
save_fig(fig, fullfile(outDir, 'H4_8'));

%% ===== Hàm phụ =====
function save_fig(fig, base)
    format_axes(fig);
    base = char(base);
    exportgraphics(fig, [base '.png'], 'Resolution', 300, ...
        'BackgroundColor', 'white');
    try
        exportgraphics(fig, [base '.pdf'], 'ContentType', 'image', ...
            'Resolution', 300, 'BackgroundColor', 'white');
    catch ME
        warning('Không xuất được PDF: %s', ME.message);
    end
    try
        savefig(fig, [base '.fig']);
    catch ME
        warning('Không lưu được .fig: %s', ME.message);
    end
end

function format_axes(fig)
    axs = findall(fig, 'Type', 'axes');
    for k = 1:numel(axs)
        ax = axs(k);
        set(ax, 'Color', 'w', 'XColor', 'k', 'YColor', 'k', 'ZColor', 'k', ...
            'GridColor', [0.15 0.15 0.15], 'GridAlpha', 0.25);
        ax.Title.Color = 'k';
        ax.Title.FontSize = 9;
        ax.Title.FontWeight = 'normal';
        ax.XLabel.Color = 'k';
        ax.YLabel.Color = 'k';
        ax.ZLabel.Color = 'k';
        if ~isempty(ax.Legend) && isvalid(ax.Legend)
            ax.Legend.TextColor = 'k';
            ax.Legend.FontSize = 8;
            ax.Legend.Color = 'w';
            ax.Legend.EdgeColor = [0.2 0.2 0.2];
        end
    end
end