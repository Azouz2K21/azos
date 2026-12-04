// Minimal binary glTF reader. See AzosGltf.h.
#include "AzosGltf.h"

#include "Dom/JsonObject.h"
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

namespace
{
	constexpr uint32 GlbMagic = 0x46546C67;     // "glTF"
	constexpr uint32 GlbVersion = 2;
	constexpr uint32 ChunkJson = 0x4E4F534A;    // "JSON"
	constexpr uint32 ChunkBin = 0x004E4942;     // "BIN\0"
	constexpr int32 GlbHeaderBytes = 12;
	constexpr int32 ChunkHeaderBytes = 8;
	constexpr int32 MaxFileBytes = 256 * 1024 * 1024;
	constexpr int32 ModeTriangles = 4;
	constexpr int32 CompByte = 5120;
	constexpr int32 CompUByte = 5121;
	constexpr int32 CompShort = 5122;
	constexpr int32 CompUShort = 5123;
	constexpr int32 CompUInt = 5125;
	constexpr int32 CompFloat = 5126;

	using FJsonArray = TArray<TSharedPtr<FJsonValue>>;

	uint32 ReadU32(const uint8* P)
	{
		return static_cast<uint32>(P[0]) | (static_cast<uint32>(P[1]) << 8) | (static_cast<uint32>(P[2]) << 16) | (static_cast<uint32>(P[3]) << 24);
	}

	int32 ComponentBytes(int32 Type)
	{
		switch (Type)
		{
		case CompByte:
		case CompUByte:
			return 1;
		case CompShort:
		case CompUShort:
			return 2;
		case CompUInt:
		case CompFloat:
			return 4;
		default:
			return 0;
		}
	}

	int32 TypeComponents(const FString& Type)
	{
		if (Type == TEXT("SCALAR")) return 1;
		if (Type == TEXT("VEC2")) return 2;
		if (Type == TEXT("VEC3")) return 3;
		if (Type == TEXT("VEC4")) return 4;
		return 0;
	}

	int32 IntField(const TSharedPtr<FJsonObject>& O, const TCHAR* Field, int32 Default)
	{
		double V = 0.0;
		return (O.IsValid() && O->TryGetNumberField(Field, V)) ? static_cast<int32>(V) : Default;
	}

	double NumberField(const TSharedPtr<FJsonObject>& O, const TCHAR* Field, double Default)
	{
		double V = 0.0;
		return (O.IsValid() && O->TryGetNumberField(Field, V)) ? V : Default;
	}

	const FJsonArray* ArrayField(const TSharedPtr<FJsonObject>& O, const TCHAR* Field)
	{
		const FJsonArray* A = nullptr;
		return (O.IsValid() && O->TryGetArrayField(Field, A)) ? A : nullptr;
	}

	TSharedPtr<FJsonObject> ObjectField(const TSharedPtr<FJsonObject>& O, const TCHAR* Field)
	{
		const TSharedPtr<FJsonObject>* P = nullptr;
		return (O.IsValid() && O->TryGetObjectField(Field, P)) ? *P : nullptr;
	}

	TSharedPtr<FJsonObject> Element(const FJsonArray* A, int32 Index)
	{
		if (A == nullptr || !A->IsValidIndex(Index) || !(*A)[Index].IsValid())
		{
			return nullptr;
		}
		return (*A)[Index]->AsObject();
	}

	bool NumberArray(const TSharedPtr<FJsonObject>& O, const TCHAR* Field, int32 Count, double* Out)
	{
		const FJsonArray* A = ArrayField(O, Field);
		if (A == nullptr || A->Num() != Count)
		{
			return false;
		}
		for (int32 I = 0; I < Count; ++I)
		{
			if (!(*A)[I].IsValid() || !(*A)[I]->TryGetNumber(Out[I]))
			{
				return false;
			}
		}
		return true;
	}

	/** A view of one accessor's elements in the binary chunk. */
	struct FAccessor
	{
		const uint8* Data = nullptr;
		int32 Count = 0;
		int32 Components = 0;
		int32 ComponentType = 0;
		int32 Stride = 0;
		bool bNormalized = false;

		double Get(int32 Element, int32 Component) const
		{
			const uint8* P = Data + static_cast<int64>(Element) * Stride + static_cast<int64>(Component) * ComponentBytes(ComponentType);
			switch (ComponentType)
			{
			case CompFloat:
			{
				float F;
				FMemory::Memcpy(&F, P, sizeof(F));
				return F;
			}
			case CompUByte:
				return bNormalized ? P[0] / 255.0 : P[0];
			case CompByte:
			{
				const int8 V = static_cast<int8>(P[0]);
				return bNormalized ? FMath::Max(V / 127.0, -1.0) : V;
			}
			case CompUShort:
			{
				uint16 V;
				FMemory::Memcpy(&V, P, sizeof(V));
				return bNormalized ? V / 65535.0 : V;
			}
			case CompShort:
			{
				int16 V;
				FMemory::Memcpy(&V, P, sizeof(V));
				return bNormalized ? FMath::Max(V / 32767.0, -1.0) : V;
			}
			case CompUInt:
			{
				uint32 V;
				FMemory::Memcpy(&V, P, sizeof(V));
				return V;
			}
			default:
				return 0.0;
			}
		}
	};

	struct FBinView
	{
		const TArray<uint8>& Bin;
		const FJsonArray* Views = nullptr;
		const FJsonArray* Accessors = nullptr;

		/** Bytes of a buffer view in the binary chunk (buffer 0 only). */
		bool View(int32 Index, const uint8*& Data, int64& Length, int32& Stride) const
		{
			const TSharedPtr<FJsonObject> V = Element(Views, Index);
			if (!V.IsValid() || IntField(V, TEXT("buffer"), 0) != 0)
			{
				return false;
			}
			const int64 Offset = IntField(V, TEXT("byteOffset"), 0);
			Length = IntField(V, TEXT("byteLength"), -1);
			Stride = IntField(V, TEXT("byteStride"), 0);
			if (Offset < 0 || Length < 0 || Offset + Length > Bin.Num())
			{
				return false;
			}
			Data = Bin.GetData() + Offset;
			return true;
		}

		bool Accessor(int32 Index, int32 WantComponents, FAccessor& Out) const
		{
			const TSharedPtr<FJsonObject> A = Element(Accessors, Index);
			FString Type;
			if (!A.IsValid() || !A->TryGetStringField(TEXT("type"), Type) || A->HasField(TEXT("sparse")))
			{
				return false;
			}
			Out.Count = IntField(A, TEXT("count"), -1);
			Out.Components = TypeComponents(Type);
			Out.ComponentType = IntField(A, TEXT("componentType"), 0);
			A->TryGetBoolField(TEXT("normalized"), Out.bNormalized);
			const int32 Bytes = ComponentBytes(Out.ComponentType) * Out.Components;
			if (Out.Count < 0 || Bytes == 0 || (WantComponents > 0 && Out.Components != WantComponents))
			{
				return false;
			}
			const uint8* Data = nullptr;
			int64 Length = 0;
			int32 Stride = 0;
			if (!View(IntField(A, TEXT("bufferView"), -1), Data, Length, Stride))
			{
				return false;
			}
			const int64 Offset = IntField(A, TEXT("byteOffset"), 0);
			Out.Stride = Stride > 0 ? Stride : Bytes;
			if (Out.Count > 0 && Offset + static_cast<int64>(Out.Count - 1) * Out.Stride + Bytes > Length)
			{
				return false;
			}
			Out.Data = Data + Offset;
			return true;
		}
	};
}

int32 FAzosGltf::FindNode(const FString& Name) const
{
	return Nodes.IndexOfByPredicate([&Name](const FAzosGltfNode& N) { return N.Name == Name; });
}

bool FAzosGltf::Load(const FString& Path, FString& Error)
{
	TArray<uint8> File;
	const int64 Size = IFileManager::Get().FileSize(*Path);
	if (Size < 0)
	{
		Error = TEXT("file not found");
		return false;
	}
	if (Size > MaxFileBytes || !FFileHelper::LoadFileToArray(File, *Path))
	{
		Error = TEXT("cannot read the file");
		return false;
	}
	if (File.Num() < GlbHeaderBytes + ChunkHeaderBytes || ReadU32(File.GetData()) != GlbMagic || ReadU32(File.GetData() + 4) != GlbVersion)
	{
		Error = TEXT("not a binary glTF 2.0 file");
		return false;
	}
	// Chunks: JSON first, then BIN
	FString JsonText;
	int64 At = GlbHeaderBytes;
	const int64 End = FMath::Min<int64>(ReadU32(File.GetData() + 8), File.Num());
	while (At + ChunkHeaderBytes <= End)
	{
		const int64 Length = ReadU32(File.GetData() + At);
		const uint32 Type = ReadU32(File.GetData() + At + 4);
		const int64 Body = At + ChunkHeaderBytes;
		if (Body + Length > End)
		{
			Error = TEXT("truncated chunk");
			return false;
		}
		if (Type == ChunkJson && JsonText.IsEmpty())
		{
			FUTF8ToTCHAR Text(reinterpret_cast<const ANSICHAR*>(File.GetData() + Body), static_cast<int32>(Length));
			JsonText = FString(Text.Length(), Text.Get());
		}
		else if (Type == ChunkBin && Bin.Num() == 0)
		{
			Bin.Append(File.GetData() + Body, static_cast<int32>(Length));
		}
		At = Body + Align(Length, 4);
	}
	TSharedPtr<FJsonObject> Root;
	const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(JsonText);
	if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid())
	{
		Error = TEXT("the JSON chunk does not parse");
		return false;
	}
	FBinView P { Bin, ArrayField(Root, TEXT("bufferViews")), ArrayField(Root, TEXT("accessors")) };

	// Images (embedded in buffer views)
	if (const FJsonArray* A = ArrayField(Root, TEXT("images")))
	{
		for (int32 I = 0; I < A->Num(); ++I)
		{
			TArray<uint8>& Out = Images.AddDefaulted_GetRef();
			const uint8* Data = nullptr;
			int64 Length = 0;
			int32 Stride = 0;
			if (P.View(IntField(Element(A, I), TEXT("bufferView"), -1), Data, Length, Stride))
			{
				Out.Append(Data, static_cast<int32>(Length));
			}
		}
	}
	const FJsonArray* Textures = ArrayField(Root, TEXT("textures"));

	// Materials
	if (const FJsonArray* A = ArrayField(Root, TEXT("materials")))
	{
		for (int32 I = 0; I < A->Num(); ++I)
		{
			const TSharedPtr<FJsonObject> M = Element(A, I);
			FAzosGltfMaterial& Out = Materials.AddDefaulted_GetRef();
			const TSharedPtr<FJsonObject> Pbr = ObjectField(M, TEXT("pbrMetallicRoughness"));
			double C[4];
			if (NumberArray(Pbr, TEXT("baseColorFactor"), 4, C))
			{
				Out.BaseColor = FLinearColor(C[0], C[1], C[2], C[3]);
			}
			if (const TSharedPtr<FJsonObject> T = ObjectField(Pbr, TEXT("baseColorTexture")))
			{
				Out.BaseColorImage = IntField(Element(Textures, IntField(T, TEXT("index"), -1)), TEXT("source"), INDEX_NONE);
			}
			Out.Metallic = NumberField(Pbr, TEXT("metallicFactor"), 1.0);
			Out.Roughness = NumberField(Pbr, TEXT("roughnessFactor"), 1.0);
			FString Mode;
			if (M.IsValid() && M->TryGetStringField(TEXT("alphaMode"), Mode))
			{
				Out.Alpha = Mode == TEXT("MASK") ? FAzosGltfMaterial::EAlpha::Mask
												 : (Mode == TEXT("BLEND") ? FAzosGltfMaterial::EAlpha::Blend : FAzosGltfMaterial::EAlpha::Opaque);
			}
			Out.AlphaCutoff = NumberField(M, TEXT("alphaCutoff"), 0.5);
			if (M.IsValid())
			{
				M->TryGetBoolField(TEXT("doubleSided"), Out.bDoubleSided);
			}
			Out.bUnlit = ObjectField(ObjectField(M, TEXT("extensions")), TEXT("KHR_materials_unlit")).IsValid();
			if (NumberArray(M, TEXT("emissiveFactor"), 3, C))
			{
				Out.Emissive = FLinearColor(C[0], C[1], C[2]);
			}
		}
	}

	// Meshes
	if (const FJsonArray* A = ArrayField(Root, TEXT("meshes")))
	{
		for (int32 I = 0; I < A->Num(); ++I)
		{
			TArray<FAzosGltfPrimitive>& Mesh = Meshes.AddDefaulted_GetRef();
			const FJsonArray* Prims = ArrayField(Element(A, I), TEXT("primitives"));
			for (int32 K = 0; Prims != nullptr && K < Prims->Num(); ++K)
			{
				const TSharedPtr<FJsonObject> Prim = Element(Prims, K);
				const TSharedPtr<FJsonObject> Attr = ObjectField(Prim, TEXT("attributes"));
				FAccessor Pos;
				if (IntField(Prim, TEXT("mode"), ModeTriangles) != ModeTriangles || !P.Accessor(IntField(Attr, TEXT("POSITION"), -1), 3, Pos))
				{
					continue; // points and lines are not drawn
				}
				FAzosGltfPrimitive Out;
				Out.Material = IntField(Prim, TEXT("material"), INDEX_NONE);
				Out.Positions.SetNum(Pos.Count);
				for (int32 V = 0; V < Pos.Count; ++V)
				{
					Out.Positions[V] = FVector3f(Pos.Get(V, 0), Pos.Get(V, 1), Pos.Get(V, 2));
				}
				FAccessor Acc;
				if (P.Accessor(IntField(Attr, TEXT("NORMAL"), -1), 3, Acc) && Acc.Count == Pos.Count)
				{
					Out.Normals.SetNum(Pos.Count);
					for (int32 V = 0; V < Pos.Count; ++V)
					{
						Out.Normals[V] = FVector3f(Acc.Get(V, 0), Acc.Get(V, 1), Acc.Get(V, 2));
					}
				}
				if (P.Accessor(IntField(Attr, TEXT("TEXCOORD_0"), -1), 2, Acc) && Acc.Count == Pos.Count)
				{
					Out.UVs.SetNum(Pos.Count);
					for (int32 V = 0; V < Pos.Count; ++V)
					{
						Out.UVs[V] = FVector2f(Acc.Get(V, 0), Acc.Get(V, 1));
					}
				}
				if (P.Accessor(IntField(Attr, TEXT("COLOR_0"), -1), 0, Acc) && Acc.Count == Pos.Count && Acc.Components >= 3)
				{
					Out.Colors.SetNum(Pos.Count);
					for (int32 V = 0; V < Pos.Count; ++V)
					{
						Out.Colors[V] = FLinearColor(Acc.Get(V, 0), Acc.Get(V, 1), Acc.Get(V, 2), Acc.Components == 4 ? Acc.Get(V, 3) : 1.0);
					}
				}
				if (P.Accessor(IntField(Prim, TEXT("indices"), -1), 1, Acc))
				{
					Out.Indices.SetNum(Acc.Count);
					for (int32 V = 0; V < Acc.Count; ++V)
					{
						Out.Indices[V] = static_cast<int32>(Acc.Get(V, 0));
					}
				}
				else
				{
					Out.Indices.SetNum(Pos.Count);
					for (int32 V = 0; V < Pos.Count; ++V)
					{
						Out.Indices[V] = V;
					}
				}
				Out.Indices.SetNum(Out.Indices.Num() / 3 * 3);
				if (Out.Indices.ContainsByPredicate([&Pos](int32 X) { return X < 0 || X >= Pos.Count; }))
				{
					Error = FString::Printf(TEXT("mesh %d has an index out of range"), I);
					return false;
				}
				TriangleCount += Out.Indices.Num() / 3;
				Mesh.Add(MoveTemp(Out));
			}
		}
	}

	// Nodes
	const FJsonArray* A = ArrayField(Root, TEXT("nodes"));
	if (A == nullptr || A->Num() == 0)
	{
		Error = TEXT("no nodes");
		return false;
	}
	Nodes.SetNum(A->Num());
	for (int32 I = 0; I < A->Num(); ++I)
	{
		const TSharedPtr<FJsonObject> N = Element(A, I);
		FAzosGltfNode& Out = Nodes[I];
		if (N.IsValid())
		{
			N->TryGetStringField(TEXT("name"), Out.Name);
		}
		Out.Mesh = IntField(N, TEXT("mesh"), INDEX_NONE);
		if (!Meshes.IsValidIndex(Out.Mesh))
		{
			Out.Mesh = INDEX_NONE;
		}
		double M[16];
		if (NumberArray(N, TEXT("matrix"), 16, M))
		{
			// Column-major in the file; Unreal's FMatrix holds the transpose (row vectors).
			FMatrix Mat;
			for (int32 R = 0; R < 4; ++R)
			{
				for (int32 C = 0; C < 4; ++C)
				{
					Mat.M[R][C] = M[R * 4 + C];
				}
			}
			const FTransform T(Mat);
			Out.Translation = T.GetTranslation();
			Out.Rotation = T.GetRotation();
			Out.Scale = T.GetScale3D();
		}
		else
		{
			double V[4];
			if (NumberArray(N, TEXT("translation"), 3, V))
			{
				Out.Translation = FVector(V[0], V[1], V[2]);
			}
			if (NumberArray(N, TEXT("rotation"), 4, V))
			{
				Out.Rotation = FQuat(V[0], V[1], V[2], V[3]).GetNormalized();
			}
			if (NumberArray(N, TEXT("scale"), 3, V))
			{
				Out.Scale = FVector(V[0], V[1], V[2]);
			}
		}
		if (const FJsonArray* Kids = ArrayField(N, TEXT("children")))
		{
			for (const TSharedPtr<FJsonValue>& K : *Kids)
			{
				double Index = -1.0;
				if (K.IsValid() && K->TryGetNumber(Index) && Index >= 0.0 && Index < A->Num() && static_cast<int32>(Index) != I)
				{
					Out.Children.Add(static_cast<int32>(Index));
				}
			}
		}
	}
	for (int32 I = 0; I < Nodes.Num(); ++I)
	{
		for (int32 K : Nodes[I].Children)
		{
			if (Nodes[K].Parent != INDEX_NONE)
			{
				Error = FString::Printf(TEXT("node %d has two parents"), K);
				return false;
			}
			Nodes[K].Parent = I;
		}
	}
	for (int32 I = 0; I < Nodes.Num(); ++I)
	{
		if (Nodes[I].Parent == INDEX_NONE)
		{
			SceneRoots.Add(I);
		}
	}
	// A cycle leaves nodes unreachable from the roots
	TArray<int32> Stack = SceneRoots;
	int32 Reached = 0;
	while (Stack.Num() > 0 && Reached <= Nodes.Num())
	{
		const int32 I = Stack.Pop();
		++Reached;
		Stack.Append(Nodes[I].Children);
	}
	if (Reached != Nodes.Num())
	{
		Error = TEXT("the node tree has a cycle");
		return false;
	}
	return true;
}
