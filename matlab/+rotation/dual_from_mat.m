function dual = dual_from_mat(mat)
    dual = [mat(3, 2);
            mat(1, 3);
            mat(2, 1)];
end