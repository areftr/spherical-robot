function I_mat = cal_I_eq(vec1, vec2)
    arguments
        vec1 (3, 1)
        vec2 = NaN
    end
    if(isnan(vec2))
        vec2 = vec1;
    end
    d = rotation.dyadic(vec1, vec2);
    I_mat = trace(d)*eye(3) - d;
end