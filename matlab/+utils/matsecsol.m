function [A, elems] = matsecsol(A, H, F, sec, x_sec)

        [n, m] = size(A);
        if n~=m
            error("A should be square")
        end
        
        rem =  setdiff(1:n, sec);
        
        A11 = A(sec, sec);
        A12 = M_dyn_aug(sec, rem);
        A21 = M_dyn_aug(rem, sec);
        A22 = M_dyn_aug(rem, rem);
        
        if det(A22) < 1e-9
            warning("Matrix can not be decomposed properly")
        end
        K = A12/A22;
        
        A_prim = A11 - K*A21;

        H_prim = H - K*H(rem, :);

end