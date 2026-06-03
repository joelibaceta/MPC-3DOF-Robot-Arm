function saveFig(fig, filepath)
%SAVEFIG  Guarda una figura como PNG de forma compatible con MATLAB y Octave.
%   En MATLAB (>=R2020a) usa exportgraphics; en su defecto usa print.
    try
        exportgraphics(fig, filepath, 'Resolution', 150);
    catch
        print(fig, filepath, '-dpng', '-r150');
    end
end
