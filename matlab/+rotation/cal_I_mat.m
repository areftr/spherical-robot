function I_mat = cal_I_mat(I_prnc, I_prdc)
    I_mat = ...
        [I_prnc(1), I_prdc(3), I_prdc(2);
         I_prdc(3), I_prnc(2), I_prdc(1);
         I_prdc(2), I_prdc(1), I_prnc(3)];
end