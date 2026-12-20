function pos = get_position(blk)
    bpos = get_param(blk, 'position');
    if size(bpos, 2) == 2
        pos = bpos';
    else
        pos = get_center(bpos);
    end
end
