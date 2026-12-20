function mat = mat_from_dual(dual)
    mat = [      0, -dual(3), dual(2);
           dual(3),       0, -dual(1);
          -dual(2),  dual(1),       0];
end