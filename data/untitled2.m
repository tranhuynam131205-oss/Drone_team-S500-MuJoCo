%% ve_h4_12.m
% Vẽ Hình 4.12 từ flight_log1.csv (chế độ lái tay)
clear; clc; close all;

%% ===== Đọc log =====
logFile = 'flight_log1.csv';
opts = {'Delimiter',';','CommentStyle','#','VariableNamingRule','preserve'};
D = readtable(logFile, opts{:});
if ~isnumeric(D.t) || all(isnan(D.t))            % thử lại nếu dấu thập phân là dấu phẩy
    D = readtable(logFile, opts{:}, 'DecimalSeparator', ',');
end
for k = 1:width(D)                                % cột nào còn là chữ thì ép về số
    if ~isnumeric(D.(k))
        D.(k) = str2double(strrep(string(D.(k)), ',', '.'));
    end
end

D.t = D.t - D.t(1);                               % dời t về 0

t  = D.t;
zd = D.zd;  z = D.z;
yd = D.yd;  y = D.y;

fprintf('File: %s | %d dòng | t = %.2f .. %.2f s\n', ...
    logFile, height(D), min(t), max(t));
fprintf('z: %.2f .. %.2f m | y: %.2f .. %.2f m\n', ...
    min(z), max(z), min(y), max(y));

%% ===== Style =====
set(groot, 'defaultAxesFontName', 'Times New Roman');
set(groot, 'defaultTextFontName', 'Times New Roman');
set(groot, 'defaultAxesFontSize', 9);
set(groot, 'defaultTextFontSize', 9);
set(groot, 'defaultAxesColor', 'w');
set(groot, 'defaultAxesXColor', 'k');
set(groot, 'defaultAxesYColor', 'k');
set(groot, 'defaultTextColor', 'k');
set(groot, 'defaultAxesGridAlpha', 0.25);

blue = [0.1216 0.4667 0.7059];

%% ===== Vẽ =====
fig = figure('Color','w','Units','inches','Position',[1 1 6.6 5.2]);
tiledlayout(2,1,'TileSpacing','compact','Padding','compact');

% (a) Độ cao
ax1 = nexttile;
plot(t, zd, 'k--', 'LineWidth', 0.9); hold on;
plot(t, z, '-', 'Color', blue, 'LineWidth', 1.5);
grid on; box on;
ylim([0 1.1]);
ylabel('độ cao (m)');
legend({'z_d (điểm đặt)','z (thực)'}, 'Location', 'northeast');
title('(a) Nhấn S: hạ độ cao, chặn dưới 0,30 m');

% (b) Vị trí ngang
ax2 = nexttile;
plot(t, yd, 'k--', 'LineWidth', 0.9); hold on;
plot(t, y, '-', 'Color', blue, 'LineWidth', 1.5);
grid on; box on;
ylim([0 2.6]);
ylabel('y (m)');
xlabel('thời gian (s)');
legend({'y_d (điểm đặt)','y (thực)'}, 'Location', 'northwest');
title('(b) Nhấn A: dịch sang trái, chặn tại 2,5 m');

set(ax1, 'XTickLabel', []);
linkaxes([ax1 ax2], 'x');
xlim(ax1, [0 max(t)]);

%% ===== Xuất ảnh =====
if ~isfolder('fig_chuong4'), mkdir('fig_chuong4'); end
exportgraphics(fig, 'fig_chuong4/H4_12.png', ...
    'Resolution', 300, 'BackgroundColor', 'white');
try
    exportgraphics(fig, 'fig_chuong4/H4_12.pdf', 'ContentType', 'image', ...
        'Resolution', 300, 'BackgroundColor', 'white');
catch ME
    warning('Không xuất được PDF: %s', ME.message);
end
try
    savefig(fig, 'fig_chuong4/H4_12.fig');
catch ME
    warning('Không lưu được .fig: %s', ME.message);
end