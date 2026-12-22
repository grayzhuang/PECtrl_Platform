function fig = PlotPeDemo()
%PLOTPEDEMO 读取 TestPc.ps1 导出的 CSV，比较指令、反馈及控制量。
% SPDX-License-Identifier: Apache-2.0

    root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    paths = {fullfile(root, 'Build', 'pc', 'winding.csv'), ...
             fullfile(root, 'Build', 'pc', 'buck.csv')};
    if ~all(cellfun(@isfile, paths))
        error('PE:Trace', '请先运行 A09_Tools/TestPc.ps1 导出两组波形。');
    end
    titles = {'静止绕组电流环', '同步 Buck 电压环'};
    labels = {'电流 (A)', '电压 (V)'};
    commands = {'电压指令 (V)', '占空比'};
    fig = figure('Name', 'PECtrl Platform', 'Color', 'white', ...
        'Position', [100 100 1080 600]);
    layout = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact');
    for index = 1:2
        trace = readmatrix(paths{index}, 'NumHeaderLines', 1);
        timeMs = trace(:, 1) * 1000;
        ax = nexttile(layout, index);
        plot(ax, timeMs, trace(:, 3), 'LineWidth', 1.6);
        hold(ax, 'on');
        plot(ax, timeMs, trace(:, 2), '--', 'LineWidth', 1.2);
        title(ax, titles{index});
        ylabel(ax, labels{index});
        legend(ax, {'反馈', '给定'}, 'Location', 'southeast');
        grid(ax, 'on');
        axis(ax, 'tight');
        ylim(ax, [0 1.1 * max(trace(:, 2))]);

        ax = nexttile(layout, index + 2);
        plot(ax, timeMs, trace(:, 4), 'Color', [0.04 0.48 0.38], 'LineWidth', 1.6);
        ylabel(ax, commands{index});
        xlabel(ax, '时间 (ms)');
        grid(ax, 'on');
        axis(ax, 'tight');
    end
end
