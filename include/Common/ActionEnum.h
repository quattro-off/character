#ifndef _ACTION_ENUM___H_
#define _ACTION_ENUM___H_


enum class EUnitMovementStatus : uint32_t
{
    move_not        = 0,
    stand           = 1 << 2,
    crouch          = 1 << 3,
    prone           = 1 << 4,
    move_stand      = 1 << 5,
    move_jump       = 1 << 6,
    move_fall       = 1 << 7,
    move_swim       = 1 << 8,
    move_crouch     = 1 << 9,
    move_ledge      = 1 << 10,
    move_on_ladder  = 1 << 11,
    move_parachute  = 1 << 12,
    
    transport_seat  = 1 << 13,
    suppression     = 1 << 14,

    stand_turn      = stand + 1,
    stand_talk      = stand + 2,

    crouch_turn     = crouch + 1,
    crouch_stand    = crouch + 2,

    prone_turn      = prone + 1,
    move_prone      = prone + 2,

    transport_sit            = transport_seat + 1,
    transport_stand,

    suppression_final        = suppression + 1,

    can_not,
    can_idle = move_crouch,
    can_jump = move_stand | move_crouch,
    //can_fall = move_all,
    //can_swim = move_all,
    can_crouch = move_stand,
    can_pron = move_stand | move_crouch,
    can_ledge = move_stand | move_crouch | move_swim,
    can_on_ladder = move_stand | move_crouch | move_swim,
    can_override = move_stand | move_crouch,
};


#endif//_ACTION_ENUM___H_
