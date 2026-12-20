function I_mat = cal_I_shift(vec)
    arguments
        vec (3, 1)
    end
    I_mat = repmat(vec, [1, 3]);
    for i = 1:3
        for j = 1:3
            I_mat(i, j) = (sum(vec.^2)*(i == j) - vec(i)*vec(j));
        end
    end
end