function new_bpos = set_position(blk, opt)
arguments
    blk
    opt.new_ref
    opt.scale
    opt.centeralize
end
    old_pos = get_param(blk, "Position");
    old_width = (old_pos(3) - old_pos(1));
    old_hight = (old_pos(4) - old_pos(2));
    new_width = old_width*opt.scale(1);
    new_hight = old_hight*opt.scale(2);
    new_bpos = [
        opt.new_ref(1), opt.new_ref(2), opt.new_ref(1) + new_width, opt.new_ref(2) + new_hight];
    if opt.centeralize
        center_shift = [new_width/2; new_hight/2];
        new_bpos = utils.bd.shift_pos(new_bpos, -center_shift);
    end
    set_param(blk, "Position", ...
        new_bpos);
end
