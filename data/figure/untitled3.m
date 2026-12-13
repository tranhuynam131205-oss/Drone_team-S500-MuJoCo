%% ve_h4_9_10_11.m
% Vẽ Hình 4.9, 4.10, 4.11 từ log mô phỏng
%   H4_9 : đối chứng công thức giải ngược roll (có căn vs không căn)
%   H4_10: sai số bám khi có / không có lực cản khí động
%   H4_11: đáp ứng xung mô-men 0,15 N·m / 0,1 s khi bay treo
clear; clc; close all;

%% ===== Style =====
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
set(groot, 'defaultTextColor', 'k');
set(groot, 'defaultAxesFontSize', 9);
set(groot, 'defaultTextFontSize', 9);
set(groot, 'defaultLineLineWidth', 0.8);
set(groot, 'defaultAxesGridAlpha', 0.25);
set(groot, 'defaultAxesTickDir', 'out');

outDir = ".";   % hình xuất ngay trong thư mục figure/
if ~isfolder(outDir), mkdir(outDir); end

%% ===== Đọc log =====
A = readLog('../flight_log_ref.csv');      % công thức hiệu chỉnh (có căn)
B = readLog('../flight_log_buggy.csv');    % công thức nguyên bản (không căn)
N = readLog('../flight_log_nodrag.csv');   % mô hình không lực cản
I = readLog('../flight_log_impulse.csv');  % xung mô-men (cảm biến lý tưởng)

%% ===== Hình 4.9 =====
tau = A.t - 3;                          % log bắt đầu bằng 3 s giữ điểm xuất phát
m9 = (tau >= 0) & (tau <= 17);

fig = figure('Color','w','Units','inches','Position',[1 1 6.6 5.2]);
tiledlayout(2,1,'TileSpacing','compact','Padding','compact');

ax1 = nexttile;
plot(tau(m9), A.yd(m9), 'k--', 'LineWidth', 0.8, 'HandleVisibility','off'); hold on;
h1 = plot(tau(m9), A.y(m9), '-', 'Color', C(1,:), 'LineWidth', 1.3);
h2 = plot(tau(m9), B.y(m9), '-', 'Color', C(2,:), 'LineWidth', 1.3);
grid on; box on;
ylabel('y (m)');
legend([h1 h2], {'có căn','không căn'}, 'Location', 'southwest');
title('(a) Vị trí ngang trục y (nét đứt: điểm đặt)');
ylim(ax1, [-3 1.5]);

ax2 = nexttile;
h3 = plot(tau(m9), A.roll_cmd(m9), '-', 'Color', C(1,:), 'LineWidth', 1.2); hold on;
h4 = plot(tau(m9), B.roll_cmd(m9), '-', 'Color', C(2,:), 'LineWidth', 1.2);
grid on; box on;
ylabel('roll_{cmd} (độ)');
xlabel('thời gian trong quỹ đạo (s)');
legend([h3 h4], {'có căn','không căn'}, 'Location', 'northeast');
title('(b) Góc lệnh roll tương ứng');
ylim(ax2, [-8 9]);

set(ax1, 'XTickLabel', []);
linkaxes([ax1 ax2], 'x');
xlim(ax1, [0 17]);
save_fig(fig, fullfile(outDir, 'H4_9'));

%% ===== Hình 4.10 =====
e3A = sqrt((A.xd-A.x).^2 + (A.yd-A.y).^2 + (A.zd-A.z).^2) * 1000;   % có cản (mm)
e3N = sqrt((N.xd-N.x).^2 + (N.yd-N.y).^2 + (N.zd-N.z).^2) * 1000;   % không cản (mm)

fig = figure('Color','w','Units','inches','Position',[1 1 6.4 3.1]);
tiledlayout(1,2,'TileSpacing','compact','Padding','compact');

ax1 = nexttile;
plot(A.t, e3A, '-', 'Color', C(1,:), 'LineWidth', 1.0); hold on;
plot(N.t, e3N, '-', 'Color', C(2,:), 'LineWidth', 1.0);
grid on; box on;
ylabel('||e|| (mm)');
xlabel('thời gian (s)');
legend({'có cản','không cản'}, 'Location', 'northeast');
title('(a) Toàn bộ quỹ đạo');
ylim(ax1, [0 1300]);

ax2 = nexttile;
plot(A.t, e3A, '-', 'Color', C(1,:), 'LineWidth', 1.1); hold on;
plot(N.t, e3N, '-', 'Color', C(2,:), 'LineWidth', 1.1);
grid on; box on;
ylabel('||e|| (mm)');
xlabel('thời gian (s)');
legend({'có cản','không cản'}, 'Location', 'northeast');
title('(b) Phóng to 12–33 s');
ylim(ax2, [0 60]);
xlim(ax1, [0 40]); xlim(ax2, [12 33]);
save_fig(fig, fullfile(outDir, 'H4_10'));

%% ===== Hình 4.11 =====
w11 = (I.t >= 11.4) & (I.t <= 14.6);                % phóng to quanh xung t=12,0 s
tref = (I.t >= 11.4) & (I.t <= 11.9);
ref  = [mean(I.x_true(tref)) mean(I.y_true(tref)) mean(I.z_true(tref))];
dx = (I.x_true - ref(1)) * 1000;
dy = (I.y_true - ref(2)) * 1000;
dz = (I.z_true - ref(3)) * 1000;

fig = figure('Color','w','Units','inches','Position',[1 1 6.6 5.0]);
tiledlayout(2,1,'TileSpacing','compact','Padding','compact');

ax1 = nexttile;
h5 = plot(I.t(w11), I.roll_true(w11), '-', 'Color', C(1,:), 'LineWidth', 1.3); hold on;
h6 = plot(I.t(w11), I.roll_cmd(w11), '--', 'Color', C(2,:), 'LineWidth', 1.0);
yl = ylim;
plot([12.0 12.0], yl, ':', 'Color', [0.4 0.4 0.4], 'LineWidth', 0.9, ...
     'HandleVisibility', 'off');
grid on; box on;
ylabel('roll (độ)');
legend([h5 h6], {'thực (qpos)','lệnh'}, 'Location', 'northeast');
title('(a) Góc nghiêng roll (vạch chấm: thời điểm xung)');
ylim(ax1, [-1 0.5]);

ax2 = nexttile;
h7 = plot(I.t(w11), dx(w11), '-', 'Color', C(1,:), 'LineWidth', 1.1); hold on;
h8 = plot(I.t(w11), dy(w11), '-', 'Color', C(2,:), 'LineWidth', 1.1);
h9 = plot(I.t(w11), dz(w11), '-', 'Color', C(3,:), 'LineWidth', 1.1);
grid on; box on;
ylabel('dịch chuyển (mm)');
xlabel('thời gian (s)');
legend([h7 h8 h9], {'\Deltax','\Deltay','\Deltaz'}, 'Location', 'northeast');
title('(b) Dịch chuyển vị trí so với trạng thái treo');
ylim(ax2, [-1 3.5]);

set(ax1, 'XTickLabel', []);
linkaxes([ax1 ax2], 'x');
xlim(ax1, [11.4 14.6]);
save_fig(fig, fullfile(outDir, 'H4_11'));

%% ===== Hàm phụ =====
function D = readLog(path)
    opts = {'Delimiter',';','CommentStyle','#','VariableNamingRule','preserve'};
    D = readtable(path, opts{:});
    if ~isnumeric(D.t) || all(isnan(D.t))
        D = readtable(path, opts{:}, 'DecimalSeparator', ',');
    end
    for k = 1:width(D)
        if ~isnumeric(D.(k))
            D.(k) = str2double(strrep(string(D.(k)), ',', '.'));
        end
    end
end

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
