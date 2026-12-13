//package teamcode.OpModes.Auto;
//
//import static com.pedropathing.ivy.commands.Commands.conditional;
//import static com.pedropathing.ivy.commands.Commands.instant;
//import static com.pedropathing.ivy.commands.Commands.waitMs;
//import static com.pedropathing.ivy.groups.Groups.sequential;
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
//
//import com.pedropathing.follower.Follower;
//import com.pedropathing.ivy.Command;
//import com.pedropathing.paths.Path;
//
//import teamcode.ComplexMath.Storage.PoseStorage;
//import teamcode.RobotContainer.Robot;
//import teamcode.RobotContainer.SubsystemCommands;
//
//public class UniversalAutos {
//
//
//
//    public Command parkAutoRoutine(Follower follower, Robot robot, SubsystemCommands subsystemCommands, PoseStorage.Alliance alliance, Path preloadShootPath, Path shootToFlower, Path flowerToShoot, Path shootToPark){
//        public Command autoRoutine(){
//            return sequential(
//                    follow(follower, preloadShootPath()),
//                    waitMs(4000),
//                    conditional(robot.vision.isRaisedCellOnHighY(alliance),
//                            sequential(
//                                    shootRoutine(),
//                                    waitMs(1000),
//                                    flowerRoutine(),
//                                    follow(follower, shootToFlower()),
//                                    waitMs(500),
//                                    follow(follower, flowerToShoot()),
//                                    conditional(robot.vision.isRaisedCellOnHighY(alliance),
//                                            sequential(
//                                                    shootRoutine(),
//                                                    follow(follower, shootToPark())
//                                            ),
//                                            follow(follower, shootToPark())
//                                    )
//                            ),
//                            alternateParkRoutine(robot, subsystemCommands, follower,**** )
//                    ),
//
//
//
//
//
//                    follow(follower, shootToFlower()),
//                    follow(follower, flowerToShoot()),
//                    follow(follower, shootToPark())
//
//            );
//
//
//        }
//    }
//
//    public Command shootRoutine(Robot robot, SubsystemCommands subsystemCommands) {
//        return sequential(
//                instant(() -> robot.shooter.setEnabled(true)),
//                waitMs(250),
//                subsystemCommands.openGate(),
//                subsystemCommands.fullIntakeCommand(),
//                waitMs(500),
//                subsystemCommands.closeGate()
//        );
//    }
//
//    public Command alternateParkRoutine(Robot robot, SubsystemCommands subsystemCommands, Follower follower, Path preloadShootToParkR) {
//        return sequential(
//                instant(() -> robot.shooter.setEnabled(false)),
//                instant(() -> robot.turretGate.moveGateToClosePos()),
//                instant(() -> robot.intake.stop()),
//                follow(follower, preloadShootToParkR())
//        );
//    }
//
//    public Command flowerRoutine(SubsystemCommands subsystemCommands){
//        return sequential(
//                subsystemCommands.activateMatchLoader(),
//                subsystemCommands.fullIntakeCommand()
//        );
//    }
//
//    */
//
//
//
//
//
//
//
//
//}
