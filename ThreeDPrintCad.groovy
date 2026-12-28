import com.neuronrobotics.bowlerstudio.creature.ICadGenerator
import com.neuronrobotics.bowlerstudio.creature.MobileBaseCadManager
import com.neuronrobotics.bowlerstudio.physics.TransformFactory
import com.neuronrobotics.bowlerstudio.vitamins.Vitamins
import com.neuronrobotics.sdk.addons.kinematics.DHLink
import com.neuronrobotics.sdk.addons.kinematics.DHParameterKinematics
import com.neuronrobotics.sdk.addons.kinematics.VitaminLocation
import com.neuronrobotics.sdk.addons.kinematics.MobileBase
import com.neuronrobotics.sdk.addons.kinematics.math.TransformNR

import eu.mihosoft.vrl.v3d.CSG
import eu.mihosoft.vrl.v3d.Cube
import eu.mihosoft.vrl.v3d.Cylinder
import eu.mihosoft.vrl.v3d.Sphere
import eu.mihosoft.vrl.v3d.Transform
import eu.mihosoft.vrl.v3d.Polygon
import eu.mihosoft.vrl.v3d.ext.org.poly2tri.PolygonUtil
import com.neuronrobotics.manifold3d.CSGManifold3d
import com.neuronrobotics.sdk.common.Log
import javafx.scene.transform.Affine
import javafx.scene.paint.Color


class ServoInsertionCutter {
	ArrayList<CSG> build(CSG servo, Closure flangeEdge, Closure slice = { solid, plane, backend -> backend.sliceAtZero(solid, plane, 0d) },
			Closure extrude = { profile, length -> extrudeProfile(profile, length) },
			Closure combine = { a, b, subtract, backend -> subtract ? backend.difference(a, b) : backend.union(a, b) }) {
		String stage = "mounting flange endpoint"
		try {
			double length = flangeEdge()
			if (!Double.isFinite(length) || length <= 0)
				throw new IllegalArgumentException("Servo mounting flange endpoint must be finite and positive: " + length)
			// This library maps local +Z to world +X with rotY(-90);
			Transform plane = new Transform().rotY(-90)
			stage = "YZ slice at X=0"
			def backend = new CSGManifold3d()
			def profiles = slice(servo, plane, backend)
			if (profiles == null || profiles.isEmpty())
				throw new IllegalArgumentException("Empty servo slice: YZ plane at X=0 produced no contours")
			def rings = profiles.collect { profile ->
				def points = profile.getPoints()
				double area = 0
				for (int j = 0; j < points.size(); j++) {
					def a = points[j]
					def b = points[(j + 1) % points.size()]
					area += a.x * b.y - b.x * a.y
				}
				if (points.size() < 3 || !Double.isFinite(area) || area == 0)
					throw new IllegalArgumentException("Invalid slice contour")
				[area: area, profile: area > 0 ? profile : profile.flipped()]
			}.sort { a, b -> Math.abs(b.area) <=> Math.abs(a.area) }
			if (rings[0].area < 0)
				throw new IllegalArgumentException("Slice has no enclosing exterior contour")
			stage = "extrusion of exterior contour"
			CSG channel = requireGeometry(extrude(rings[0].profile, length))
			// Enclosing contours precede holes and nested islands;
			for (int i = 1; i < rings.size(); i++) {
				stage = "extrusion of contour " + i
				CSG solid = requireGeometry(extrude(rings[i].profile, length))
				stage = "combination of contour " + i
				channel = requireGeometry(combine(channel, solid, rings[i].area < 0, backend))
			}
			stage = "channel placement"
			channel = requireGeometry(channel.transformed(plane))
			stage = "subtract servo from extrusion"
			CSG clearance = requireGeometry(combine(channel, servo, true, backend))
			Log.debug("Servo insertion cutter: " + profiles.size() + " YZ contours at X=0; +X extrusion=" + length
				+ "; servo triangles=" + servo.getTriCount() + "; channel triangles=" + channel.getTriCount()
				+ "; clearance triangles=" + clearance.getTriCount() + "; returning two separate objects")
			return [servo, clearance]
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			reportFailure("Servo insertion cutter failed during " + stage + "; retaining servo-only hole geometry", error)
			return [servo]
		}
	}

	double mountingFlangeEdge(Map dimensions) {
		double thin = dimensions.servoThinDimentionThickness
		double thick = dimensions.servoThickDimentionThickness
		double flange = dimensions.flangeLongDimention
		if (![thin, thick, flange].every { Double.isFinite(it) && it > 0 } || flange < thick)
			throw new IllegalArgumentException("Invalid servo body or mounting flange dimensions: " + [thin, thick, flange])
		// Match servoFactory's shaft origin; rotz(90) maps its +Y flange edge to +X;
		return thin / 2 + (flange - thick) / 2
	}

	void reportFailure(String message, Throwable error) {
		int previousLevel = Log.getMinimumPrintLevel()
		Log.enableErrorPrint()
		Log.setMinimumPrintLevel(Math.min(previousLevel, Log.getMinimumPrintLevel()))
		Log.error(message)
		Log.error(error)
	}

	private CSG requireGeometry(CSG solid) {
		if (solid == null || solid.getTriCount() == 0)
			throw new IllegalStateException("Geometry operation returned no polygons")
		return solid
	}

	private CSG extrudeProfile(Polygon profile, double length) {
		// Build caps and sides explicitly; propagate triangulation errors instead of returning a placeholder cube;
		Transform rise = new Transform().movez(length)
		def faces = []
		for (Polygon triangle : PolygonUtil.triangulatePolygon(profile)) {
			faces.add(triangle.flipped())
			faces.add(triangle.transformed(rise))
		}
		def bottom = profile.getPoints()
		def top = profile.transformed(rise).getPoints()
		for (int i = 0; i < bottom.size(); i++) {
			int next = (i + 1) % bottom.size()
			faces.add(Polygon.fromPoints([bottom[next], top[i], bottom[i]]))
			faces.add(Polygon.fromPoints([bottom[next], top[next], top[i]]))
		}
		return requireGeometry(new CSG(faces))
	}
}

class ServoMountingScrews {
	double dimension(Map configuration, String name) {
		if (!(configuration[name] instanceof Number))
			throw new IllegalArgumentException("Missing numeric vitamin configuration: " + name)
		double value = configuration[name].doubleValue()
		if (!Double.isFinite(value) || value <= 0)
			throw new IllegalArgumentException("Invalid vitamin configuration " + name + "=" + value)
		return value
	}

	List<VitaminLocation> update(def holder, VitaminLocation servo, String limbName, int limbIndex, int linkNumber,
			double servoRotation, String screwType, String screwSize, Map servoDimensions, Map screwDimensions,
			double flangeEdge, double sideClearance, double axisZOffset, double headFaceOffset) {
		if (limbIndex < 0 || linkNumber < 0)
			throw new IllegalArgumentException("Screw naming requires the owning limb index and link number")
		if (![sideClearance, axisZOffset, headFaceOffset].every { Double.isFinite(it) } || sideClearance < 0)
			throw new IllegalArgumentException("Invalid mounting screw placement offsets")
		double headDiameter = dimension(screwDimensions, "headDiameter")
		double headHeight = dimension(screwDimensions, "headHeight")
		double halfSpacing = (dimension(servoDimensions, "servoThinDimentionThickness") + headDiameter) / 2 + sideClearance
		double z = -dimension(servoDimensions, "flangeThickness") / 2 + axisZOffset
		String prefix = "servoMount/" + limbName + "/link-" + linkNumber + "/" + servo.getName() + "/"
		def desired = [-1, 1].collect { side ->
			String name = prefix + "limb-" + limbIndex + (side < 0 ? "/minusY" : "/plusY")
			// Screw shaft points along local -Z; head top is at +headHeight;
			Transform local = new Transform().rotY(-90)
				.move(flangeEdge - headHeight + headFaceOffset, side * halfSpacing, z)
				.rotz(servoRotation - 90)
			Transform pose = TransformFactory.nrToCSG(servo.getLocation()).apply(local)
			[name: name, pose: TransformFactory.csgToNR(pose)]
		}
		List<VitaminLocation> result = []
		boolean wasPaused = holder.isPauseEvents()
		holder.setPauseEvents(true)
		try {
			for (def target : desired) {
				VitaminLocation screw = holder.getVitamins().find { it.getName() == target.name }
				if (screw == null) {
					screw = new VitaminLocation(false, target.name, screwType, screwSize, target.pose)
					screw.setFrame(servo.getFrame())
					holder.addVitamin(screw)
				} else {
					if (screw.getType() != screwType) screw.setType(screwType)
					if (screw.getSize() != screwSize) screw.setSize(screwSize)
					if (screw.isScript()) screw.setScript(false)
					if (screw.getFrame() != servo.getFrame()) screw.setFrame(servo.getFrame())
					if (screw.getLocation().getXml() != target.pose.getXml()) screw.setLocation(target.pose)
				}
				result.add(screw)
			}
			// Remove this pair's previous index-based names after limb reordering;
			for (def stale : holder.getVitamins().findAll { it.getName().startsWith(prefix) && !desired.any { target -> target.name == it.getName() } })
				holder.removeVitamin(stale)
		} finally {
			holder.setPauseEvents(wasPaused)
		}
		Log.debug("Servo mounting screws: " + result.collect { it.getName() } + "; " + screwType + " " + screwSize
			+ "; head face X=" + (flangeEdge + headFaceOffset) + "; Y=+/-" + halfSpacing + "; Z=" + z)
		return result
	}
}

class ServoLid {
	CSG requireGeometry(CSG shape, String stage) {
		if (shape == null || shape.getTriCount() == 0)
			throw new IllegalStateException("Servo lid " + stage + " returned no geometry")
		return shape
	}

	CSG build(CSG servo, CSG extrusion, double length, List screws, double diameterAllowance, int faces) {
		if (screws.size() != 2)
			throw new IllegalArgumentException("Servo lid requires exactly two registered mounting screws")
		if (!Double.isFinite(length) || length <= 0 || !Double.isFinite(diameterAllowance) || diameterAllowance <= 0 || faces < 3)
			throw new IllegalArgumentException("Invalid servo lid cylinder dimensions")
		def cylinders = screws.collect { screw ->
			double radius = (screw.headDiameter + diameterAllowance) / 2
			// The cylinder ends at the screw's head-top plane and extends toward its tip;
			requireGeometry(new Cylinder(radius, radius, length, faces).toCSG().toZMax()
				.movez(screw.headHeight).transformed(screw.pose), "cylinder")
		}
		def backend = new CSGManifold3d()
		CSG bridge = requireGeometry(backend.hull(cylinders as CSG[]), "cylinder hull")
		CSG lid = requireGeometry(backend.union(bridge, extrusion.clone()), "extrusion union")
		lid = requireGeometry(backend.difference(lid, servo), "servo subtraction")
		for (def screw : screws)
			lid = requireGeometry(backend.difference(lid, screw.solid), "screw subtraction")
		lid.setIsHole(false)
		lid.setColor(Color.RED)
		Log.debug("Servo lid: cylinder diameter=" + (screws[0].headDiameter + diameterAllowance)
			+ "; thickness=" + length + "; triangles=" + lid.getTriCount() + "; red solid; servo and two screws subtracted")
		return lid
	}
}

class myCadGen implements ICadGenerator{

	final ServoInsertionCutter servoCutter = new ServoInsertionCutter()
	final ServoMountingScrews servoMountingScrews = new ServoMountingScrews()
	final ServoLid servoLid = new ServoLid()
	double lidCylinderDiameterAllowance = 0.2
	String mountingScrewVitaminType = "chamferedScrew"
	String mountingScrewVitaminSize = "Num4_HalfInch_12"
	double mountingScrewSideClearance = 1.5
	double mountingScrewAxisZOffset = 0
	double mountingScrewHeadFaceOffset = 0

	final double SERVOhORNCIRCLERad = 12
	final double SERVOhORNCIRCLERHeight = 9
	final double SupportPinDistanceFromBottom = 2
	final double SupportPinDiameter = 10
	final double SupportPinHeight = 5
	final int NumberOfFaces = 64
	CSG mountKeepaway = new Cylinder(SERVOhORNCIRCLERad-2,SERVOhORNCIRCLERad-2, SERVOhORNCIRCLERHeight,NumberOfFaces).toCSG().toZMin()
	
	eu.mihosoft.vrl.v3d.parametrics.CSGDatabaseInstance csgdb;
	double offsetFromLinkToMounts = 30
	public myCadGen(eu.mihosoft.vrl.v3d.parametrics.CSGDatabaseInstance db) {
		csgdb=db;
	}
	private ArrayList<CSG> placedVitamins(def vitamins, Affine manipulator, TransformNR offset = new TransformNR(), boolean wireFrame = true, double servoRotation = 90, Map mountingScrewPairs = [:]) {
		ArrayList<CSG> placedParts = []
		// Bake poses into geometry; CaDoodle creates fresh meshes without mesh-only offsets;
		for (def vitamin : vitamins.findAll { wireFrame || it.getType() != "hobbyServo" }) {
			try {
				CSG origin = MobileBaseCadManager.vitaminMakeCSG(csgdb, vitamin)
				boolean isServo = vitamin.getType() == "hobbyServo"
				def parts = isServo ? servoCutter.build(origin.rotz(90), {
					servoCutter.mountingFlangeEdge(Vitamins.getConfiguration(vitamin.getType(), vitamin.getSize()))
				}) : [origin]
				boolean hasLid = false
				if (isServo && parts.size() == 2) {
					try {
						parts[1] = buildServoLid(vitamin, servoRotation, parts[0], parts[1], mountingScrewPairs.get(vitamin.getName(), []))
						hasLid = true
					} catch (VirtualMachineError | ThreadDeath fatal) {
						throw fatal
					} catch (Throwable error) {
						servoCutter.reportFailure("Failed to build servo lid; retaining servo hole geometry", error)
						parts = [parts[0]]
					}
				}
				for (int partIndex = 0; partIndex < parts.size(); partIndex++) {
					CSG part = parts[partIndex]
					boolean isLid = hasLid && partIndex == 1
					appendGeometry(placedParts, "vitamin " + vitamin.getType()) {
						CSG local = isServo ? part.rotz(servoRotation-90) : part
						CSG placed = local.transformed(TransformFactory.nrToCSG(vitamin.getLocation()))
							.transformed(TransformFactory.nrToCSG(offset))
						placed.syncProperties(csgdb, origin)
						if (isServo)
							placed.setIsHole(!isLid)
						if (isLid) {
							placed.setColor(Color.RED)
							placed.getStorage().set("servo-lid", true)
							placed.setManufacturing({ CSG incoming -> incoming })
						}
						placed.setIsWireFrame(isServo ? false : wireFrame)
						placed.setManipulator(manipulator)
						return placed
					}
				}
			} catch (VirtualMachineError | ThreadDeath fatal) {
				throw fatal
			} catch (Throwable error) {
				servoCutter.reportFailure("Failed to load vitamin " + vitamin.getType() + "; retaining previously generated geometry", error)
			}
		}
		return placedParts
	}
	private CSG buildServoLid(def vitamin, double servoRotation, CSG servo, CSG extrusion, List<VitaminLocation> screws) {
		if (screws.size() != 2)
			throw new IllegalArgumentException("No complete mounting screw pair for " + vitamin.getName())
		Transform toSliceFrame = new Transform().rotZ(90 - servoRotation)
			.apply(TransformFactory.nrToCSG(vitamin.getLocation()).inverse())
		def screwGeometry = screws.collect { screw ->
			Map dimensions = Vitamins.getConfiguration(screw.getType(), screw.getSize())
			Transform pose = toSliceFrame.copy().apply(TransformFactory.nrToCSG(screw.getLocation()))
			[headDiameter: servoMountingScrews.dimension(dimensions, "headDiameter"),
			 headHeight: servoMountingScrews.dimension(dimensions, "headHeight"), pose: pose,
			 solid: MobileBaseCadManager.vitaminMakeCSG(csgdb, screw).transformed(pose)]
		}
		Map servoDimensions = Vitamins.getConfiguration(vitamin.getType(), vitamin.getSize())
		double flangeLength = servoMountingScrews.dimension(servoDimensions, "flangeLongDimention")
		double bodyLength = servoMountingScrews.dimension(servoDimensions, "servoThickDimentionThickness")
		double cylinderHeight = (flangeLength - bodyLength) / 2
		return servoLid.build(servo, extrusion, cylinderHeight, screwGeometry, lidCylinderDiameterAllowance, NumberOfFaces)
	}

	private void appendGeometry(ArrayList<CSG> back, String stage, Closure generate) {
		try {
			CSG shape = generate()
			if (shape == null || shape.getTriCount() == 0)
				throw new IllegalStateException(stage + " returned no geometry")
			back.add(shape)
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			servoCutter.reportFailure("Failed to generate " + stage + "; retaining previously generated geometry", error)
		}
	}
	private CSG hornMount(def hornVitamin, TransformNR offset, Affine manipulator) {
		CSG horn = MobileBaseCadManager.vitaminMakeCSG(csgdb, hornVitamin)
		CSG mount = new Cylinder(SERVOhORNCIRCLERad,SERVOhORNCIRCLERad, SERVOhORNCIRCLERHeight,NumberOfFaces).toCSG().toZMin()
			.difference(horn.intersect(mountKeepaway))
			.transformed(TransformFactory.nrToCSG(hornVitamin.getLocation()))
			.transformed(TransformFactory.nrToCSG(offset))
		mount.setManipulator(manipulator)
		return mount
	}
	private CSG supportPin(double servoHalfHeight, Affine manipulator) {
		double radius = SupportPinDiameter / 2
		double gapRadius = (SupportPinDiameter + 5) / 2
		double chamfer = 1
		CSG pin = new Cylinder(radius-chamfer, radius, chamfer, NumberOfFaces).toCSG().toZMin()
			.union(new Cylinder(radius, radius, SupportPinHeight-chamfer, NumberOfFaces).toCSG().toZMin().movez(chamfer))
			.union(new Cylinder(gapRadius, gapRadius, SupportPinDistanceFromBottom, NumberOfFaces).toCSG().toZMin().movez(SupportPinHeight))
			.movez(-servoHalfHeight-SupportPinDistanceFromBottom-SupportPinHeight)
		pin.setManipulator(manipulator)
		return pin
	}
	private CSG footWithRod(DHLink link, Affine manipulator) {
		double linkLength = Math.abs(link.getR())
		if (offsetFromLinkToMounts < 0 || offsetFromLinkToMounts >= linkLength)
			throw new IllegalArgumentException("offsetFromLinkToMounts must be nonnegative and less than the final link length")

		CSG rod = new Cylinder(5, 5, linkLength - offsetFromLinkToMounts, NumberOfFaces).toCSG().toZMin()
			.roty(90)
		CSG foot = new Sphere(7.5).toCSG().union(rod)
		foot.setManipulator(manipulator)
		return foot
	}
	private Map registerServoMountingScrews(DHParameterKinematics limb, int linkNumber, double servoRotation) {
		Map pairs = [:]
		try {
			def configuration = limb.getLinkConfiguration(linkNumber)
			def servos = configuration.getVitamins().findAll { it.getType() == "hobbyServo" }
			if (servos.isEmpty()) return pairs
			def manager = MobileBaseCadManager.get(csgdb, configuration)
			if (manager == null)
				throw new IllegalStateException("Cannot name mounting screws without the owning CAD manager for " + limb.getScriptingName())
			int limbIndex = manager.getMobileBase().getAllDHChains().indexOf(limb)
			Map screwDimensions = Vitamins.getConfiguration(mountingScrewVitaminType, mountingScrewVitaminSize)
			for (VitaminLocation servo : servos) {
				Map servoDimensions = Vitamins.getConfiguration(servo.getType(), servo.getSize())
				pairs[servo.getName()] = servoMountingScrews.update(configuration, servo, limb.getScriptingName(), limbIndex, linkNumber,
					servoRotation, mountingScrewVitaminType, mountingScrewVitaminSize, servoDimensions, screwDimensions,
					servoCutter.mountingFlangeEdge(servoDimensions), mountingScrewSideClearance,
					mountingScrewAxisZOffset, mountingScrewHeadFaceOffset)
			}
		} catch (VirtualMachineError | ThreadDeath fatal) {
			throw fatal
		} catch (Throwable error) {
			servoCutter.reportFailure("Failed to register servo mounting screws; retaining servo geometry", error)
		}
		return pairs
	}

	@Override
	public ArrayList<CSG> generateCad(DHParameterKinematics d, int i) {
		def conf = d.getLinkConfiguration(i)
		double servoRotation = i == 1 ? 180 : 90
		def servo = Vitamins.getConfiguration(conf.getElectroMechanicalType(), conf.getElectroMechanicalSize())
		double halfHeight = servo.servoShaftSideHeight / 2
		conf.getElectroMechanicalVitamin().getLocation().setZ(
			halfHeight - servo.bottomOfFlangeToTopOfBody + servo.flangeThickness)
		conf.getShaftVitamin().getLocation().setZ(halfHeight)
		Map mountingScrewPairs = registerServoMountingScrews(d, i, servoRotation)
		TransformNR offset = d.getDHStep(i).inverse();
		
		ArrayList<CSG> back =[]

		Affine lastLinkAffine = i==0? d.getRootListener() :d.getListener(i-1);
		Affine manipulator = d.getListener(i);
		
		back.addAll(placedVitamins(d.getAbstractLink(i).getOriginVitamins(),
				manipulator,offset,false,servoRotation,mountingScrewPairs));
		back.addAll(placedVitamins(d.getAbstractLink(i).getDefaultVitamins(),
				manipulator,new TransformNR(),false,servoRotation,mountingScrewPairs));
		back.addAll(placedVitamins(d.getAbstractLink(i).getPreviousLinkVitamins(),
				lastLinkAffine,new TransformNR(),false,servoRotation,mountingScrewPairs));
		for(CSG c:back) {
			c.getStorage().set("no-physics",true)
		}
		back.addAll(placedVitamins(d.getAbstractLink(i).getOriginVitamins(),
				manipulator,offset,true,servoRotation,mountingScrewPairs));
		back.addAll(placedVitamins(d.getAbstractLink(i).getDefaultVitamins(),
				manipulator,new TransformNR(),true,servoRotation,mountingScrewPairs));
		back.addAll(placedVitamins(d.getAbstractLink(i).getPreviousLinkVitamins(),
				lastLinkAffine,new TransformNR(),true,servoRotation,mountingScrewPairs));
		for(CSG c:back) {
			if( c!=null && !c.getStorage().getValue("servo-lid").orElse(false)) {
				c.setManufacturing({return null})
				c.setIsHole(true);
			}
		}
		appendGeometry(back, "horn mount") { hornMount(conf.getShaftVitamin(), offset, manipulator) }
		appendGeometry(back, "support pin") { supportPin(halfHeight, lastLinkAffine) }
		if (i == d.getNumberOfLinks() - 1) {
			appendGeometry(back, "foot") { footWithRod(d.getChain().getLinks().get(i), manipulator) }
		}
		return back;
	}

	@Override
	public ArrayList<CSG> generateBody(MobileBase b) {
		ArrayList<CSG> back =[]
		back.addAll(placedVitamins(b.getVitamins(),b.getRootListener(),new TransformNR(),false));
		for(CSG c:back) {
			c.getStorage().set("no-physics",true)
		}
		back.addAll(placedVitamins(b.getVitamins(),b.getRootListener()));
		for(CSG c:back) {
			if (!c.getStorage().getValue("servo-lid").orElse(false))
				c.setManufacturing({return null})
		}
		for(DHParameterKinematics kin:b.getAllDHChains()) {
			CSG limbRoot =new Cube(1).toCSG()
			limbRoot.setManipulator(kin.getRootListener())
			back.add(limbRoot)

		}
		return back;
	}
	
	
}

return new myCadGen(csgdb)


