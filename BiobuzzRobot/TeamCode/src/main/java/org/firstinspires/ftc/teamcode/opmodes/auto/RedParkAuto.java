package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

/** RED side of ParkAuto: everything is in ParkAuto.java. */
@Autonomous(name = "AUTO RED: park only", group = "Competition", preselectTeleOp = "TeleOp")
public class RedParkAuto extends ParkAuto {
    @Override
    protected Alliance side() { return Alliance.RED; }
}
