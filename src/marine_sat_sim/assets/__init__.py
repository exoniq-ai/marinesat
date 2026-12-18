"""Data-driven package descriptors; installed parts stay in components."""
from .models import AssetDefinition, AssetReference, AssetComposition, DatasetProvenance
from .registry import AssetRegistry

__all__=['AssetDefinition','AssetReference','AssetComposition','DatasetProvenance','AssetRegistry']
