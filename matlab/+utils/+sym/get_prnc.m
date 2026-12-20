function output = get_prnc(str)
    output = zeros(3, 1, 'sym');
    output(1, 1) = sym(str + "_xx", 'real');
    output(2, 1) = sym(str + "_yy", 'real');
    output(3, 1) = sym(str + "_zz", 'real');
end
