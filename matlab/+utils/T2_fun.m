function mat = T2_fun(vec1, vec2)
    vec1_mat = rotation.mat_from_dual(vec1);
    vec2_mat = rotation.mat_from_dual(vec2);
    mat = -vec1_mat*vec2_mat;
    % mat = dot(r1, r2)*eye(3) - r2*r1';
end