function s = smoothing(val, val_crit)
    arguments
        val (1, :)
        val_crit 
    end
    r = val./val_crit;
    s = (r<1).*(3*r.^2 - 2*r.^3) + (r>=1);
    % if val < val_crit
    %     ratio = val/val_crit;
    %     s = 3*ratio.^2 - 2*ratio.^3;
    % else
    %     s = val*0 + 1;
    % end
end