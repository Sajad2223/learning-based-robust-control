function util_savefig(fig, fileBase)
%UTIL_SAVEFIG Save a figure as PNG and PDF without GUI interaction.

[folder, ~, ~] = fileparts(fileBase);
if ~exist(folder, 'dir')
    mkdir(folder);
end

pngFile = [fileBase, '.png'];
pdfFile = [fileBase, '.pdf'];

try
    exportgraphics(fig, pngFile, 'Resolution', 180);
catch
    saveas(fig, pngFile);
end

try
    exportgraphics(fig, pdfFile, 'ContentType', 'vector');
catch
    try
        print(fig, pdfFile, '-dpdf', '-bestfit');
    catch ME
        warning('util_savefig:pdfFailed', 'Could not save PDF %s: %s', pdfFile, ME.message);
    end
end
end
