function ff = proj_ff(ff_mag, vt)
    arguments
        ff_mag (1, :)
        vt (2, :)
    end
    
    vt_mag = vecnorm(vt, 2, 1);
    if vt_mag > eps
       ff = -vt./vt_mag.*ff_mag;
    else
        ff = vt*0;
    end
end