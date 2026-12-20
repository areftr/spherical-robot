function R = R_from_seq(rotSeq_charArray)
    nRotations = length(rotSeq_charArray);
    Rx = @rotation.Rx;
    Ry = @rotation.Rx;
    Rz = @rotation.Rx;

    fun_argumnets = "@(";
    fun_body = " ";
    for iRot_idx = 1:nRotations - 1
        i_arg = "angle_" + string(iRot_idx);
        fun_argumnets =  fun_argumnets +  i_arg+ ",";
        fun_body = fun_body + "rotation.R" + string(rotSeq_charArray(iRot_idx)) + "(" + i_arg + ")" + "*";
    end
    i_arg = "angle_" + string(nRotations);
    fun_argumnets = fun_argumnets +  "angle_" + string(nRotations) + ")";
    fun_body = fun_body + "rotation.R" + string(rotSeq_charArray(nRotations)) + "(" + i_arg + ")";

    R = str2func(fun_argumnets + fun_body);  
end

